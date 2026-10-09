/* Open loop test: measure the static curve T(D) of the heated load.
 *
 * Walks a list of increasing duty plateaus and waits for each one to reach thermal steady state.
 * D-, D0 and D+ (the duty levels holding ~55, 60 and ~65 °C) are then read off the resulting
 * points offline, by fitting a line over the 55-65 °C region.
 *
 * Serial output: CSV, one line per sample period, and the table of steady state plateaus at the end.
 * Lines starting with '#' are comments; lines starting with a letter are ESP-IDF log lines.
 */

#include <ctype.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "driver/ledc.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/adc_channel.h" // the GPIO -> ADC channel mapping, instead of transcribing it in a comment
#include "soc/soc.h"          // APB_CLK_FREQ

/* ------------------------------------------------------------------- heater (PWM) ------------ */
#define HEATER_PWM_GPIO         32 // GPIO32 ("D32"); not a strapping pin, and output capable
#define HEATER_PWM_SPEED_MODE   LEDC_LOW_SPEED_MODE // the esp32 also has LEDC_HIGH_SPEED_MODE, which updates the duty in hardware
#define HEATER_PWM_TIMER        LEDC_TIMER_0
#define HEATER_PWM_CHANNEL      LEDC_CHANNEL_0
#define HEATER_PWM_RESOLUTION   LEDC_TIMER_13_BIT // duty resolution, in bits
#define HEATER_PWM_FREQ_HZ      5000
#define HEATER_PWM_CLK          LEDC_USE_APB_CLK // pinned, so the assert below is about the clock actually used

#define HEATER_PWM_FULL_DUTY    (1u << HEATER_PWM_RESOLUTION) // 100% duty; the duty range is [0, 2**duty_resolution]

// the LEDC timer divides the source clock by `freq_hz`, and the duty resolution has to fit in that
// quotient: freq_hz * 2**duty_resolution <= src_clk_freq
_Static_assert((uint64_t)HEATER_PWM_FREQ_HZ * HEATER_PWM_FULL_DUTY <= APB_CLK_FREQ,
               "HEATER_PWM_FREQ_HZ and HEATER_PWM_RESOLUTION do not fit in the LEDC source clock");

/* duty setpoints are kept in tenths of a percent, so each one stays an integer constant */
#define HEATER_DUTY_MAX_PCT_X10 80 // 8.0%: at 12 V each 50R resistor then averages ~0.23 W, under its 1/4 W rating
#define DUTY_COUNTS_FROM_PCT_X10(pct_x10) \
        ((HEATER_PWM_FULL_DUTY * (unsigned)(pct_x10) + 500) / 1000) // rounded to the nearest count

/* ------------------------------------------------------------------- LM35 sensors (ADC) ------ */
#define LM35_ADC_UNIT            ADC_UNIT_1
#define LM35_TAMB_ADC_CHANNEL    ADC1_GPIO34_CHANNEL // GPIO34 ("D34"), channel 6
#define LM35_TPROC_ADC_CHANNEL   ADC1_GPIO35_CHANNEL // GPIO35 ("D35"), channel 7
#define LM35_ADC_ATTEN           ADC_ATTEN_DB_0 // ~950 mV of full scale => ~95 °C, the whole range this test needs
#define LM35_ADC_DEFAULT_VREF_MV 1100 // only used if eFuse doesn't have calibration data
#define LM35_MV_PER_C            10.0f // the LM35 outputs 10 mV/°C

#define SAMPLE_PERIOD_MS         1000 // Ti of the lab script
#define READS_PER_SAMPLE         50 // num of equally spaced samples from each sensor read every `SAMPLE_PERIOD_MS`
#define READ_INTERVAL_TICKS      (pdMS_TO_TICKS(SAMPLE_PERIOD_MS) / READS_PER_SAMPLE) // must be int
#define READS_LOST_PER_SAMPLE_MAX 5 // a failed read is dropped from the average; past this the sample is untrustworthy

// the reads can only be equally spaced if the interval between them is a whole number of RTOS ticks
_Static_assert((SAMPLE_PERIOD_MS * configTICK_RATE_HZ) % (1000 * READS_PER_SAMPLE) == 0,
               "SAMPLE_PERIOD_MS / READS_PER_SAMPLE must be a whole number of RTOS ticks");
_Static_assert(READS_LOST_PER_SAMPLE_MAX < READS_PER_SAMPLE,
               "READS_LOST_PER_SAMPLE_MAX has to leave at least one usable read to average");

/* ------------------------------------------------------------------- safety ------------------ */
#define TEMP_TRIP_C             70.0f // hard ceiling on the load temperature
#define SENSOR_MV_MIN           50  // ~5 °C: a reading this low means the sensor is shorted or unpowered
#define SENSOR_MV_MAX           900 // ~90 °C: a reading this high is at the top of the 0 dB range, so it may be clipped
#define TPROC_UNDER_TAMB_MAX_C  5.0f // the load cannot sit this far below ambient; if it reads so, a sensor is wrong
#define ABORT_KEY               'q' // sent over the serial monitor to stop the test

/* ------------------------------------------------------------------- steady state detection -- */
#define SS_WINDOW_S             180 // the temperature slope is measured over a window this long
#define SS_WINDOW_SAMPLES       (SS_WINDOW_S * 1000 / SAMPLE_PERIOD_MS)
#define SS_SLOPE_MAX_C_PER_MIN  0.06f // 0.001 °C/s; on a 1st order rise of ~35 °C it leaves ~0.35 °C to settle
#define SS_MIN_DWELL_S          600  // a plateau is never called settled before this, whatever the slope says
#define SS_MAX_DWELL_S          2700 // give up on the plateau, record it as not settled and move on

_Static_assert(SS_WINDOW_S * 1000 % SAMPLE_PERIOD_MS == 0,
               "SS_WINDOW_S must be a whole number of sample periods");
// both ways out of a plateau wait longer than the window, so it is always full by the time it is read
_Static_assert(SS_MIN_DWELL_S >= SS_WINDOW_S && SS_MAX_DWELL_S > SS_MIN_DWELL_S,
               "a plateau has to last long enough to fill the steady state window before it can end");

/* ------------------------------------------------------------------- static curve ------------ */
/* increasing duty plateaus, in tenths of a percent. 0% is the cold reference that checks the two
   sensors against each other; the heated walk then starts at 4%, because anything below it settles
   well under 55 °C and would not feed the fit. The trade: if the rig turns out to run hotter than
   ~11 °C per % of duty, the 4% plateau trips at TEMP_TRIP_C instead of measuring. */
static const int PLATEAU_DUTY_PCT_X10[] = {0, 40, 50, 60, 70, 80};
#define PLATEAU_COUNT   ((int)(sizeof PLATEAU_DUTY_PCT_X10 / sizeof *PLATEAU_DUTY_PCT_X10))

#define STOP_OVER_C     66.0f // a plateau settling above this already brackets the 65 °C target, so the walk can stop

static const char *HEATER_TAG   = "TIP31C PWM GPIO32 (\"D32\")";
static const char *SAMPLING_TAG = "sampling";
static const char *TEST_TAG     = "open loop test";

typedef enum {
    PHASE_PLATEAU,  // walking the duty plateaus to build T(D); the only phase that commands the heater
    PHASE_DONE,     // test over, heater off, still logging so the cool down is on record
    PHASE_TRIPPED,  // the safety path took over, heater off; latched until the next reset
} phase_t;

static const char *const PHASE_LABEL[] = {"plateau", "done", "tripped"}; // indexed by `phase_t`

typedef struct {
    uint32_t duty_counts;
    float    t_proc_c;  // mean over the steady state window, not just the last sample
    float    t_amb_c;
    bool     settled;   // false if the plateau timed out instead of meeting the slope criterion
} plateau_result_t;

/* the duty in the LEDC registers, written only by the two heater functions below */
static uint32_t heater_duty;

/* the test's state. It is file scope so that the one function that ends the test can latch and report
   it without being handed the whole thing, and so the tables stay off the main task's 3584 byte stack */
static phase_t          phase = PHASE_PLATEAU;
static int              plateaus_done; // also the index of the plateau in progress
static int64_t          dwell_start_us;
static plateau_result_t plateau_results[PLATEAU_COUNT];

/* the steady state window: `ss_at()` is the only thing that knows how the ring is ordered */
static float ss_t_hist[SS_WINDOW_SAMPLES];
static float ss_ta_hist[SS_WINDOW_SAMPLES];
static int   ss_head; // where the next sample goes; with the window full, also the oldest one
static bool  ss_full;




/* --- the only way the heater is ever turned off. Safe to call at any time and more than once, and it
       deliberately checks nothing: an ESP_ERROR_CHECK here could abort with the load still energized */
static void heater_off(void)
{
    ledc_set_duty(HEATER_PWM_SPEED_MODE, HEATER_PWM_CHANNEL, 0);
    ledc_update_duty(HEATER_PWM_SPEED_MODE, HEATER_PWM_CHANNEL);
    // idle_level = 0, and `flags.output_invert` is left cleared, so the pin parks low and the base gets no current
    ledc_stop(HEATER_PWM_SPEED_MODE, HEATER_PWM_CHANNEL, 0);
    heater_duty = 0;
}

/* --- the only way the heater is ever turned on, so the resistor power limit is enforced in one place,
       in the same unit the plateaus are written in */
static esp_err_t heater_set_duty_pct_x10(int duty_pct_x10)
{
    if ((unsigned)duty_pct_x10 > HEATER_DUTY_MAX_PCT_X10) { // unsigned, so a negative duty is caught too
        ESP_LOGE(HEATER_TAG, "refused a duty of %d.%d %%: over the %d.%d %% limit",
                 duty_pct_x10 / 10, duty_pct_x10 % 10,
                 HEATER_DUTY_MAX_PCT_X10 / 10, HEATER_DUTY_MAX_PCT_X10 % 10);
        return ESP_ERR_INVALID_ARG;
    }

    const uint32_t duty_counts = DUTY_COUNTS_FROM_PCT_X10(duty_pct_x10);

    esp_err_t err = ledc_set_duty(HEATER_PWM_SPEED_MODE, HEATER_PWM_CHANNEL, duty_counts); // stages the new duty
    if (err == ESP_OK)
        err = ledc_update_duty(HEATER_PWM_SPEED_MODE, HEATER_PWM_CHANNEL);                 // applies it to the output
    if (err == ESP_OK)
        heater_duty = duty_counts;
    return err;
}

static float duty_pct_from_counts(uint32_t duty_counts)
{
    return 100.0f * (float)duty_counts / (float)HEATER_PWM_FULL_DUTY;
}

/* --- non blocking poll of the serial console: with no UART driver installed the VFS read returns
       right away, and reports "nothing there" as end of file, which has to be cleared before the
       next poll or every later read would short circuit to EOF as well */
static bool abort_requested(void)
{
    bool abort   = false;
    int  ignored = 0;

    for (int c = fgetc(stdin); c != EOF; c = fgetc(stdin)) {
        if (toupper((unsigned char)c) == toupper((unsigned char)ABORT_KEY))
            abort = true;
        else if (c != '\r' && c != '\n')
            ignored++;
    }
    clearerr(stdin);

    // one warning for the whole batch: writing to the UART busy waits, and a pasted line of text would
    // otherwise hold the loop long enough to delay the next reads, with the heater still modulating
    if (ignored > 0)
        ESP_LOGW(TEST_TAG, "ignored %d character(s) from the console; send '%c' to abort the test",
                 ignored, ABORT_KEY);

    return abort;
}

static void ss_reset(void)
{
    ss_head = 0;
    ss_full = false;
}

static void ss_push(float t_proc_c, float t_amb_c)
{
    ss_t_hist[ss_head]  = t_proc_c;
    ss_ta_hist[ss_head] = t_amb_c;
    ss_head = (ss_head + 1) % SS_WINDOW_SAMPLES;
    if (ss_head == 0)
        ss_full = true; // the window wrapped, so it holds SS_WINDOW_SAMPLES samples from here on
}

static int ss_at(int k) // k == 0 is the oldest sample in a full window
{
    return (ss_head + k) % SS_WINDOW_SAMPLES;
}

/* --- least squares slope of (T - Ta) over a full window, in °C/min. Working on T - Ta instead of T
       is what keeps a drifting room from passing for a plateau still on its way up. The samples are
       equally spaced, so the sum of the squared deviations of the sample index has the closed form
       n*(n^2 - 1)/12.
       Single precision on purpose: this core has no hardware `double`, and here `float` carries four
       orders of magnitude more precision than the decision needs. The partial sums reach ~1e5, where
       the float epsilon is ~0.008, so 180 roundings leave an error of ~0.1 against a numerator of
       ~486 at the threshold -- 0.02%, against sensor noise thousands of times larger */
static float ss_slope_c_per_min(void)
{
    if (!ss_full)
        return 0.0f; // not enough history yet to tell a slope from noise

    const float mean_k = (SS_WINDOW_SAMPLES - 1) / 2.0f;
    float       num    = 0.0f;
    for (int k = 0; k < SS_WINDOW_SAMPLES; k++)
        num += ((float)k - mean_k) * (ss_t_hist[ss_at(k)] - ss_ta_hist[ss_at(k)]);
    const float den = SS_WINDOW_SAMPLES * ((float)SS_WINDOW_SAMPLES * SS_WINDOW_SAMPLES - 1.0f) / 12.0f;

    return num / den * (60000.0f / SAMPLE_PERIOD_MS); // per sample -> per minute
}

/* --- window means: these, and not the last sample, are the steady state values worth recording,
       since averaging SS_WINDOW_SAMPLES of them shrinks the leftover sensor noise once more */
static void ss_window_mean(float *out_t_proc_c, float *out_t_amb_c)
{
    double t_sum = 0.0, ta_sum = 0.0;
    for (int k = 0; k < SS_WINDOW_SAMPLES; k++) {
        t_sum  += ss_t_hist[ss_at(k)];
        ta_sum += ss_ta_hist[ss_at(k)];
    }
    *out_t_proc_c = (float)(t_sum  / SS_WINDOW_SAMPLES);
    *out_t_amb_c  = (float)(ta_sum / SS_WINDOW_SAMPLES);
}

static void print_plateau_table(void)
{
    printf("#\n# ==== static curve T(D): fit a line over the 55-65 C points to get D-, D0 and D+ ====\n");
    printf("# plateau,duty_counts,duty_pct,T_C,Ta_C,dT_C,settled\n");
    for (int i = 0; i < plateaus_done; i++)
        printf("# %d,%lu,%.3f,%.2f,%.2f,%.2f,%d\n",
               i,
               plateau_results[i].duty_counts,
               duty_pct_from_counts(plateau_results[i].duty_counts),
               plateau_results[i].t_proc_c,
               plateau_results[i].t_amb_c,
               plateau_results[i].t_proc_c - plateau_results[i].t_amb_c,
               plateau_results[i].settled
            );
}

/* --- the single exit from the test: nothing else turns the heater off for good, latches a phase or
       prints the table, so "stop and say why" cannot drift between the paths that need it */
static void stop_test(phase_t new_phase, const char *reason)
{
    heater_off();
    phase = new_phase;

    if (new_phase == PHASE_TRIPPED)
        ESP_LOGE(TEST_TAG, "ABORTED: %s", reason);
    else
        ESP_LOGI(TEST_TAG, "test over, %s; heater off, still logging the cool down", reason);

    print_plateau_table();
}

/* --- arms the plateau at `plateaus_done`: duty, a fresh window and a fresh dwell clock */
static esp_err_t begin_plateau(void)
{
    const esp_err_t err = heater_set_duty_pct_x10(PLATEAU_DUTY_PCT_X10[plateaus_done]);
    if (err != ESP_OK)
        return err;

    ss_reset();
    dwell_start_us = esp_timer_get_time();
    ESP_LOGI(TEST_TAG, "plateau %d of %d: %.3f %% duty (%lu counts)",
             plateaus_done, PLATEAU_COUNT, duty_pct_from_counts(heater_duty), heater_duty);
    return err;
}




void app_main() {
    /* --- the heater is configured first and left at 0% duty, so that any later failure finds an
           output that is already parked. Up to the end of the setup an abort is harmless, which is why
           ESP_ERROR_CHECK is used here and nowhere past the point where the load can be energized:
           its abort() does not run the shutdown handlers */

    // config struct for the LEDC timer, which sets the PWM frequency and the duty resolution
    const ledc_timer_config_t timer_cfg = {
        .speed_mode      = HEATER_PWM_SPEED_MODE,
        .duty_resolution = HEATER_PWM_RESOLUTION,
        .timer_num       = HEATER_PWM_TIMER,
        .freq_hz         = HEATER_PWM_FREQ_HZ,
        .clk_cfg         = HEATER_PWM_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    // config struct for the LEDC channel, which binds the timer above to the output pin
    const ledc_channel_config_t channel_cfg = {
        .gpio_num   = HEATER_PWM_GPIO,
        .speed_mode = HEATER_PWM_SPEED_MODE,
        .channel    = HEATER_PWM_CHANNEL,
        .timer_sel  = HEATER_PWM_TIMER,
        .duty       = 0, // heater off until the test sets a duty
        .hpoint     = 0, // the pulse begins at the start of each PWM period
        .sleep_mode = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD, // default: no PWM output while the system is in light sleep
        .flags      = {.output_invert = 0}, // a low pin has to mean a cold load, parked output included
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel_cfg));

    // covers esp_restart(), the one path the IDF documents these handlers for
    ESP_ERROR_CHECK(esp_register_shutdown_handler(heater_off));

    /* --- reject an overloading plateau list before anything is energized, not halfway up the curve */
    for (int i = 0; i < PLATEAU_COUNT; i++) {
        if ((unsigned)PLATEAU_DUTY_PCT_X10[i] > HEATER_DUTY_MAX_PCT_X10) {
            ESP_LOGE(HEATER_TAG, "plateau %d asks for %d.%d %% duty, over the %d.%d %% limit; test not started",
                     i, PLATEAU_DUTY_PCT_X10[i] / 10, PLATEAU_DUTY_PCT_X10[i] % 10,
                     HEATER_DUTY_MAX_PCT_X10 / 10, HEATER_DUTY_MAX_PCT_X10 % 10);
            heater_off();
            return;
        }
    }

    adc_oneshot_unit_handle_t adc_handle;

    // config struct for the ADC oneshot driver instance
    const adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id  = LM35_ADC_UNIT,        // unit 1
        .ulp_mode = ADC_ULP_MODE_DISABLE, // ADC ULP mode is disabled => ADC controlled by CPU
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc_handle));

    // config struct for the ADC channels that will read the outputs of both LM35
    const adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = LM35_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, LM35_TAMB_ADC_CHANNEL,  &chan_cfg));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, LM35_TPROC_ADC_CHANNEL, &chan_cfg));

    adc_cali_handle_t adc_cali_handle = NULL;
    // config struct for the calibration params for the LM35 output values, since both have the same atten
    const adc_cali_line_fitting_config_t cali_config = {
        .unit_id      = LM35_ADC_UNIT,
        .atten        = LM35_ADC_ATTEN,
        .bitwidth     = ADC_BITWIDTH_DEFAULT,
        .default_vref = LM35_ADC_DEFAULT_VREF_MV,
    };
    ESP_ERROR_CHECK(adc_cali_create_scheme_line_fitting(&cali_config, &adc_cali_handle));

    // the abort key is polled one character at a time, so stdin must not sit on a buffered line
    setvbuf(stdin, NULL, _IONBF, 0);

    /* --- the capture carries its own settings, so a CSV file stays readable without the source at hand */
    printf("#\n# open loop test for the PWM operating point\n");
    printf("# PWM: GPIO%d, %d Hz, %d bit (%u counts of full scale), duty limit %u counts (%d.%d %%)\n",
           HEATER_PWM_GPIO, HEATER_PWM_FREQ_HZ, HEATER_PWM_RESOLUTION, HEATER_PWM_FULL_DUTY,
           DUTY_COUNTS_FROM_PCT_X10(HEATER_DUTY_MAX_PCT_X10),
           HEATER_DUTY_MAX_PCT_X10 / 10, HEATER_DUTY_MAX_PCT_X10 % 10);
    printf("# sampling: %d ms, %d reads averaged per sample; trip over %.1f C\n",
           SAMPLE_PERIOD_MS, READS_PER_SAMPLE, TEMP_TRIP_C);
    printf("# steady state: |d(T-Ta)/dt| <= %.3f C/min over %d s, dwell %d..%d s\n",
           SS_SLOPE_MAX_C_PER_MIN, SS_WINDOW_S, SS_MIN_DWELL_S, SS_MAX_DWELL_S);
    printf("# send '%c' over this port to abort\n#\n", ABORT_KEY);
    printf("t_s,duty_counts,duty_pct,T_C,Ta_C,dT_C,slope_C_per_min,plateau,phase\n");

    if (begin_plateau() != ESP_OK) {
        heater_off();
        return; // the very first duty could not be written, so there is nothing to measure
    }

    TickType_t last_wake_time = xTaskGetTickCount(); // must hold the current tick count before the first `xTaskDelayUntil()`
    while (1) {
        int lm35_tamb_out_raw_sum = 0, lm35_tproc_out_raw_sum = 0,
            lm35_tamb_out_mv = 0,      lm35_tproc_out_mv = 0,
            reads = 0, late_reads = 0;

        /* --- read both LM35 sensors `READS_PER_SAMPLE` times, equally spaced over one sample period: */
        for (int i = 0; i < READS_PER_SAMPLE; i++) {
            // waits for the next instant of a fixed grid of ticks; pdFALSE means that instant had already passed
            if (xTaskDelayUntil(&last_wake_time, READ_INTERVAL_TICKS) == pdFALSE)
                late_reads++;

            int lm35_tamb_out_raw = 0, lm35_tproc_out_raw = 0;
            /* --- read both LM35 sensors; the pair is dropped unless both reads worked, so that one
                   divisor covers the two sums and a half read never enters the average */
            if (adc_oneshot_read(adc_handle, LM35_TAMB_ADC_CHANNEL,  &lm35_tamb_out_raw ) == ESP_OK &&
                adc_oneshot_read(adc_handle, LM35_TPROC_ADC_CHANNEL, &lm35_tproc_out_raw) == ESP_OK) {
                lm35_tamb_out_raw_sum  += lm35_tamb_out_raw;  // uncalibrated value
                lm35_tproc_out_raw_sum += lm35_tproc_out_raw; // uncalibrated value
                reads++;
            }
        }

        /* --- from here to the end of the loop the code runs between the last read of this period and the first
               read of the next one, so it must take less than one read interval, or that next read will be late: */

        const int64_t  now_us      = esp_timer_get_time(); // µs since boot
        const uint32_t duty_counts = heater_duty; // the duty in effect during this sample, before any abort below

        bool sample_ok = (reads >= READS_PER_SAMPLE - READS_LOST_PER_SAMPLE_MAX);
        if (sample_ok) {
            // rounded to the nearest integer, since `adc_cali_raw_to_voltage()` takes an `int`
            const int  lm35_tamb_out_raw_avg = ( lm35_tamb_out_raw_sum + reads / 2) / reads;
            const int lm35_tproc_out_raw_avg = (lm35_tproc_out_raw_sum + reads / 2) / reads;

            sample_ok = (adc_cali_raw_to_voltage(adc_cali_handle,  lm35_tamb_out_raw_avg, &lm35_tamb_out_mv ) == ESP_OK &&
                         adc_cali_raw_to_voltage(adc_cali_handle, lm35_tproc_out_raw_avg, &lm35_tproc_out_mv) == ESP_OK);
        }

        // NaN rather than 0.00 on a bad sample, so no reader can mistake it for a measurement
        const float t_amb_c  = sample_ok ? lm35_tamb_out_mv  / LM35_MV_PER_C : NAN;
        const float t_proc_c = sample_ok ? lm35_tproc_out_mv / LM35_MV_PER_C : NAN;

        if (late_reads > 0)
            ESP_LOGW(SAMPLING_TAG, "%d of %d reads were late in this sample period", late_reads, READS_PER_SAMPLE);

        /* --- safety, checked before anything else is done with this sample, and only while the heater
               is still being commanded: once stopped, a glitched sample has nothing left to abort */
        if (phase == PHASE_PLATEAU) {
            const char *trip_reason = NULL;

            if (!sample_ok)
                trip_reason = "too few usable ADC reads";
            else if (t_proc_c > TEMP_TRIP_C)
                trip_reason = "load over the temperature limit";
            else if (lm35_tamb_out_mv  < SENSOR_MV_MIN || lm35_tamb_out_mv  > SENSOR_MV_MAX ||
                     lm35_tproc_out_mv < SENSOR_MV_MIN || lm35_tproc_out_mv > SENSOR_MV_MAX)
                trip_reason = "sensor voltage out of range";
            else if (t_proc_c < t_amb_c - TPROC_UNDER_TAMB_MAX_C)
                trip_reason = "load reads colder than ambient";

            if (trip_reason != NULL) {
                ESP_LOGE(TEST_TAG, "sample at the abort: T %d mV / %.2f C, Ta %d mV / %.2f C, %d of %d reads usable",
                         lm35_tproc_out_mv, t_proc_c, lm35_tamb_out_mv, t_amb_c, reads, READS_PER_SAMPLE);
                stop_test(PHASE_TRIPPED, trip_reason);
            } else if (abort_requested()) {
                // not a fault: a deliberate stop ends the test the same way a finished walk does
                stop_test(PHASE_DONE, "aborted from the serial console");
            }
        }

        float slope_c_per_min = 0.0f;
        if (phase == PHASE_PLATEAU) {
            ss_push(t_proc_c, t_amb_c);
            slope_c_per_min = ss_slope_c_per_min();
        }

        printf("%.1f,%lu,%.3f,%.2f,%.2f,%.2f,%.4f,%d,%s\n",
               now_us / 1e6, duty_counts, duty_pct_from_counts(duty_counts),
               t_proc_c, t_amb_c, t_proc_c - t_amb_c, slope_c_per_min, plateaus_done, PHASE_LABEL[phase]);

        if (phase != PHASE_PLATEAU)
            continue; // the heater is off; keep sampling so the cool down stays on record

        const double dwell_s   = (now_us - dwell_start_us) / 1e6;
        const bool   settled   = dwell_s >= SS_MIN_DWELL_S && fabsf(slope_c_per_min) <= SS_SLOPE_MAX_C_PER_MIN;
        const bool   timed_out = dwell_s >= SS_MAX_DWELL_S;
        if (!ss_full || (!settled && !timed_out))
            continue;

        /* --- the plateau is over, one way or the other: record it, then step up or close the curve */
        float t_proc_mean_c, t_amb_mean_c;
        ss_window_mean(&t_proc_mean_c, &t_amb_mean_c);
        if (!settled)
            ESP_LOGW(TEST_TAG, "gave up waiting after %.0f s: |d(T-Ta)/dt| is still %.3f C/min",
                     dwell_s, slope_c_per_min);

        plateau_results[plateaus_done] = (plateau_result_t){
            .duty_counts = duty_counts,
            .t_proc_c    = t_proc_mean_c,
            .t_amb_c     = t_amb_mean_c,
            .settled     = settled,
        };
        ESP_LOGI(TEST_TAG, "plateau %d done after %.0f s: D = %lu counts (%.3f %%), T = %.2f C, Ta = %.2f C%s",
                 plateaus_done, dwell_s, duty_counts, duty_pct_from_counts(duty_counts),
                 t_proc_mean_c, t_amb_mean_c, settled ? "" : " (NOT settled)");
        plateaus_done++;

        if (settled && t_proc_mean_c >= STOP_OVER_C)
            stop_test(PHASE_DONE, "the targets are bracketed"); // no reason to climb further
        else if (plateaus_done >= PLATEAU_COUNT)
            stop_test(PHASE_DONE, "the plateau list is finished");
        else if (begin_plateau() != ESP_OK)
            stop_test(PHASE_TRIPPED, "the duty could not be written");
    }

}
