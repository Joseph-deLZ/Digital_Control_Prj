/* Open loop test: walk the heater duty up in fixed steps and log both LM35 sensors.
 *
 * The duty starts at HEATER_DUTY_START_COUNTS and climbs by HEATER_DUTY_STEP_COUNTS each time the
 * load temperature settles. The test ends once the load sensor reads TEMP_STOP_C: the heater
 * is turned off and the cool down is logged.
 *
 * Serial output: CSV, one line per sample period. Every other line starts with '#'.
 *
 * The heater and LM35 drivers are copies of lib/heater and lib/lm35 at commit c33222f, so later
 * changes to those libraries cannot change this test. Their interfaces come before the test
 * settings and their implementations after `loop()`. Only lib/moving_slope is still included.
 */

#include <Arduino.h>

#include "esp_system.h" // esp_register_shutdown_handler()
#include "soc/soc.h"    // APB_CLK_FREQ
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <inttypes.h>
#include <math.h>

#include <moving_slope.h>

/* the lines that are not CSV all start with '#', so a parser can tell them apart; the log ones also
   carry a level and a tag, the way the ESP-IDF log lines did */
#define LOG_LINE(level, tag, fmt, ...) Serial.printf("# " level " " tag ": " fmt "\n", ##__VA_ARGS__)

/* ------------------------------------------------------------------- heater.h ---------------- */
/*
    PWM drive of the heated load (GPIO32 -> TIP31C base), through the LEDC peripheral.
    The duty is kept in counts of the PWM scale: [0, HEATER_PWM_FULL_DUTY], where the full scale is 100%.
*/

#define HEATER_PWM_GPIO       32 // GPIO32 ("D32")
#define HEATER_PWM_CHANNEL    0  // LEDC channel for which the speed mode and timer are defined by the Arduino core
#define HEATER_PWM_RESOLUTION 16 // duty cycle resolution, in bits
#define HEATER_PWM_FREQ_HZ    1000

#define HEATER_PWM_FULL_DUTY  (1u << HEATER_PWM_RESOLUTION) // 100% duty

uint32_t heater_init(void);
void     heater_off(void);
void     heater_set_duty(uint32_t duty_counts);
uint32_t heater_duty(void);

float heater_duty_pct(uint32_t duty_counts);
void  heater_duty_bin(uint32_t duty_counts, char out[HEATER_PWM_RESOLUTION + 1]);

/* ------------------------------------------------------------------- lm35.h ------------------ */
/*
    The two LM35 sensors, ambient (Ta) and load (T). Each one is read many times per sample period,
    on a fixed grid of RTOS ticks, and averaged.
*/

#define LM35_TAMB_GPIO        34 // GPIO34 ("D34"), ADC1 channel 6
#define LM35_TPROC_GPIO       35 // GPIO35 ("D35"), ADC1 channel 7
#define LM35_MV_PER_C         10.0f // the LM35 outputs 10 mV/°C

#define LM35_SAMPLE_PERIOD_MS 1000 // Ti of the lab script
#define LM35_READS_PER_SAMPLE 50   // num of equally spaced reads from each sensor every `LM35_SAMPLE_PERIOD_MS`

/* one sample period: both sensors averaged over LM35_READS_PER_SAMPLE reads */
struct lm35_sample_t {
    float tamb_mv;
    float tproc_mv;
    float t_amb_c;
    float t_proc_c;
    int   late_reads; // reads whose instant had already passed when the task got to them
};

void          lm35_init(void);        // call it last in `setup()`: it also starts the grid the reads are paced on
lm35_sample_t lm35_read_sample(void); // blocks for one sample period

/* ------------------------------------------------------------------- duty walk --------------- */
/* in counts of the 16 bit scale (65536 counts = 100%). The load is 3x 150R resistors in parallel, at 12 V */
#define HEATER_DUTY_START_COUNTS 9830 // ~15.0%
#define HEATER_DUTY_STEP_COUNTS  655  // ~1.0%

// the walk may climb the whole scale, up to the last step that still fits in HEATER_PWM_RESOLUTION
// binary digits; TEMP_STOP_C is what is meant to end it, long before that
#define PLATEAU_COUNT ((int)((HEATER_PWM_FULL_DUTY - 1 - HEATER_DUTY_START_COUNTS) / HEATER_DUTY_STEP_COUNTS) + 1)

static_assert(HEATER_DUTY_STEP_COUNTS > 0 && HEATER_DUTY_START_COUNTS < HEATER_PWM_FULL_DUTY,
              "the duty walk has to start inside the PWM scale and go up");

/* ------------------------------------------------------------------- stop -------------------- */
#define TEMP_STOP_C             67.0f // the test ends once the load reads this

/* ------------------------------------------------------------------- settling detection ------ */
#define SLOPE_FIT_WINDOW_S         180 // the temperature slope is measured over a window this long
#define SLOPE_FIT_WINDOW_SAMPLES   (SLOPE_FIT_WINDOW_S * 1000 / LM35_SAMPLE_PERIOD_MS)
#define SETTLE_SLOPE_MAX_C_PER_MIN 0.06f // 0.001 °C/s
#define PLATEAU_MIN_S              600  // a plateau is never called settled before this, whatever the slope says
#define PLATEAU_MAX_S              2700 // give up on the plateau, report it as not settled and move on

static_assert(SLOPE_FIT_WINDOW_S * 1000 % LM35_SAMPLE_PERIOD_MS == 0,
              "SLOPE_FIT_WINDOW_S must be a whole number of sample periods");
// both ways out of a plateau wait longer than the window, so it is always full by the time it is read
static_assert(PLATEAU_MIN_S >= SLOPE_FIT_WINDOW_S && PLATEAU_MAX_S > PLATEAU_MIN_S,
              "a plateau has to last long enough to fill the slope fit window before it can end");

enum phase_t {
    PHASE_PLATEAU,  // walking the duty plateaus; the only phase that commands the heater
    PHASE_DONE,     // test over, heater off, still logging so the cool down is on record
};

struct test_state_t {
    phase_t  phase;
    int      plateau;        // index of the plateau in progress; its duty is START + plateau * STEP
    uint32_t dwell_start_ms; // `millis()` when the plateau in progress began
};

/* at file scope because `setup()` and `loop()` share them */
static test_state_t   test = {PHASE_PLATEAU, 0, 0};
static float          dT_slope_buf[SLOPE_FIT_WINDOW_SAMPLES]; // T - Ta: working on the difference keeps a drifting
static moving_slope_t dT_slope;                               // room from passing for a plateau still on its way up




/* --- the single exit from the test: nothing else turns the heater off for good or latches a phase,
       so "stop and say why" cannot drift between the paths that need it */
static void stop_test(const char *reason)
{
    heater_off();
    test.phase = PHASE_DONE;
    LOG_LINE("INFO", "test", "test over, %s; heater off, still logging the cool down", reason);
}

/* --- arms the plateau at `test.plateau`: duty, a fresh window and a fresh dwell clock */
static void begin_plateau(void)
{
    heater_set_duty(HEATER_DUTY_START_COUNTS + (uint32_t)test.plateau * HEATER_DUTY_STEP_COUNTS);
    moving_slope_clear(&dT_slope);
    test.dwell_start_ms = millis();

    char duty_bin[HEATER_PWM_RESOLUTION + 1];
    heater_duty_bin(heater_duty(), duty_bin);
    LOG_LINE("INFO", "test", "plateau %d: %" PRIu32 " counts (%s), %.3f %% duty",
             test.plateau, heater_duty(), duty_bin, heater_duty_pct(heater_duty()));
}

/* --- for a failure during `setup()`: with nothing measured yet there is no test to stop, so the
       firmware parks here with the heater off instead of running `loop()` half configured */
static void halt(const char *reason)
{
    heater_off();
    LOG_LINE("ERROR", "test", "not started: %s", reason);
    for (;;)
        delay(1000);
}




void setup()
{
    // with a TX ring buffer `Serial.printf()` returns as soon as the text is queued. Without one it
    // blocks until the text fits in the 128 byte UART FIFO, and the lines that end a plateau (up to
    // ~350 bytes) would hold the loop for ~19 ms, about a whole read interval. Only takes effect
    // before `begin()`
    Serial.setTxBufferSize(1024);
    Serial.begin(115200); // the `monitor_speed` of platformio.ini

    // the heater comes first and is left off, so that any later failure finds an output already parked
    const uint32_t pwm_freq_hz = heater_init();
    if (pwm_freq_hz == 0)
        halt("the heater PWM could not be set up (LEDC timer or shutdown handler)");

    moving_slope_init(&dT_slope, dT_slope_buf, SLOPE_FIT_WINDOW_SAMPLES);

    /* --- the capture carries its own settings, so a CSV file stays readable without the source at hand */
    Serial.printf("#\n# open loop test: duty walk of the heated load\n");
    Serial.printf("# PWM: GPIO%d, %d Hz (LEDC reports %" PRIu32 " Hz), %d bit (%u counts of full scale)\n",
                  HEATER_PWM_GPIO, HEATER_PWM_FREQ_HZ, pwm_freq_hz, HEATER_PWM_RESOLUTION, HEATER_PWM_FULL_DUTY);
    Serial.printf("# duty walk: from %d counts (%.3f %%) in steps of %d counts (%.3f %%), until the load reads %.1f C\n",
                  HEATER_DUTY_START_COUNTS, heater_duty_pct(HEATER_DUTY_START_COUNTS),
                  HEATER_DUTY_STEP_COUNTS,  heater_duty_pct(HEATER_DUTY_STEP_COUNTS),
                  TEMP_STOP_C);
    Serial.printf("# sampling: %d ms, %d reads averaged per sample\n",
                  LM35_SAMPLE_PERIOD_MS, LM35_READS_PER_SAMPLE);
    Serial.printf("# settling: |d(T-Ta)/dt| <= %.3f C/min over %d s, dwell %d..%d s\n#\n",
                  SETTLE_SLOPE_MAX_C_PER_MIN, SLOPE_FIT_WINDOW_S, PLATEAU_MIN_S, PLATEAU_MAX_S);
    Serial.printf("t_s,duty_counts,duty_bin,duty_pct,T_C,Ta_C,dT_C,slope_C_per_min,plateau\n");

    begin_plateau();

    lm35_init(); // last, since it starts the grid the reads are paced on
}

/* one sample period per call */
void loop()
{
    const lm35_sample_t s = lm35_read_sample();

    /* --- from here to the end of the loop the code runs between the last read of this period and the first
           read of the next one, so it must take less than one read interval, or that next read will be late: */

    const uint32_t now_ms      = millis();
    const uint32_t duty_counts = heater_duty(); // the duty in effect during this sample, before any stop below

    if (s.late_reads > 0)
        LOG_LINE("WARN", "sampling", "%d of %d reads were late in this sample period",
                 s.late_reads, LM35_READS_PER_SAMPLE);

    /* --- the stop, checked before anything else is done with this sample, and only while the heater
           is still being commanded */
    if (test.phase == PHASE_PLATEAU && s.t_proc_c >= TEMP_STOP_C)
        stop_test("the load reached the stop temperature");

    float slope_c_per_min = 0.0f;
    if (test.phase == PHASE_PLATEAU) {
        moving_slope_add(&dT_slope, s.t_proc_c - s.t_amb_c);
        slope_c_per_min = moving_slope_per_sample(&dT_slope) * (60000.0f / LM35_SAMPLE_PERIOD_MS); // -> per minute
    }

    char duty_bin[HEATER_PWM_RESOLUTION + 1];
    heater_duty_bin(duty_counts, duty_bin);
    Serial.printf("%.1f,%" PRIu32 ",%s,%.3f,%.2f,%.2f,%.2f,%.4f,%d\n",
                  now_ms / 1e3, duty_counts, duty_bin, heater_duty_pct(duty_counts),
                  s.t_proc_c, s.t_amb_c, s.t_proc_c - s.t_amb_c, slope_c_per_min, test.plateau);

    if (test.phase != PHASE_PLATEAU)
        return; // the heater is off; keep sampling so the cool down stays on record

    const float dwell_s   = (float)(now_ms - test.dwell_start_ms) / 1e3f;
    const bool  settled   = dwell_s >= PLATEAU_MIN_S && fabsf(slope_c_per_min) <= SETTLE_SLOPE_MAX_C_PER_MIN;
    const bool  timed_out = dwell_s >= PLATEAU_MAX_S;
    if (!dT_slope.full || (!settled && !timed_out))
        return;

    /* --- the plateau is over, one way or the other: report it, then step up */
    if (!settled)
        LOG_LINE("WARN", "test", "gave up waiting after %.0f s: |d(T-Ta)/dt| is still %.3f C/min",
                 dwell_s, slope_c_per_min);
    LOG_LINE("INFO", "test", "plateau %d done after %.0f s: D = %" PRIu32 " counts (%.3f %%), last sample T = %.2f C, Ta = %.2f C%s",
             test.plateau, dwell_s, duty_counts, heater_duty_pct(duty_counts),
             s.t_proc_c, s.t_amb_c, settled ? "" : " (NOT settled)");
    test.plateau++;

    if (test.plateau >= PLATEAU_COUNT)
        stop_test("the duty walk reached the top of the PWM scale");
    else
        begin_plateau();
}




/* ------------------------------------------------------------------- heater.cpp -------------- */
// the LEDC timer divides its source clock by `freq_hz`, and the duty resolution has to fit in that
// quotient: freq_hz * 2**duty_resolution <= src_clk_freq. The fastest source on the esp32 is the
// 80 MHz APB clock, so at 16 bit the frequency can't go past ~1220 Hz
static_assert((uint64_t)HEATER_PWM_FREQ_HZ * HEATER_PWM_FULL_DUTY <= APB_CLK_FREQ,
              "HEATER_PWM_FREQ_HZ and HEATER_PWM_RESOLUTION do not fit in the LEDC source clock");

/* the duty in the LEDC registers, written only by `heater_off()` and `heater_set_duty()` */
static uint32_t duty_counts_now;

uint32_t heater_init(void)
{
    const uint32_t freq_hz = ledcSetup(HEATER_PWM_CHANNEL, HEATER_PWM_FREQ_HZ, HEATER_PWM_RESOLUTION);
    if (freq_hz == 0)
        return 0;
    ledcAttachPin(HEATER_PWM_GPIO, HEATER_PWM_CHANNEL);
    heater_off();

    // covers esp_restart(), the one path the IDF documents these handlers for
    if (esp_register_shutdown_handler(heater_off) != ESP_OK)
        return 0;

    return freq_hz;
}

/* --- the only way the heater is ever turned off. Safe to call at any time and more than once, and it
       deliberately checks nothing */
void heater_off(void)
{
    ledcWrite(HEATER_PWM_CHANNEL, 0); // 0% duty: the pin stays low, so the base gets no current
    duty_counts_now = 0;
}

void heater_set_duty(uint32_t duty_counts)
{
    ledcWrite(HEATER_PWM_CHANNEL, duty_counts);
    duty_counts_now = duty_counts;
}

uint32_t heater_duty(void)
{
    return duty_counts_now;
}

float heater_duty_pct(uint32_t duty_counts)
{
    return 100.0f * (float)duty_counts / (float)HEATER_PWM_FULL_DUTY;
}

/* --- the duty as HEATER_PWM_RESOLUTION binary digits, most significant first and zero padded, so the
       bit pattern reads straight off the LEDC scale and every line keeps the same width. The full scale
       itself needs one digit more, so it doesn't fit */
void heater_duty_bin(uint32_t duty_counts, char out[HEATER_PWM_RESOLUTION + 1])
{
    for (int i = 0; i < HEATER_PWM_RESOLUTION; i++)
        out[i] = ((duty_counts >> (HEATER_PWM_RESOLUTION - 1 - i)) & 1u) ? '1' : '0';
    out[HEATER_PWM_RESOLUTION] = '\0';
}

/* ------------------------------------------------------------------- lm35.cpp ---------------- */
#define LM35_ADC_ATTEN      ADC_0db // ~950 mV of full scale => ~95 °C, above anything the rig reaches
#define READ_INTERVAL_TICKS (pdMS_TO_TICKS(LM35_SAMPLE_PERIOD_MS) / LM35_READS_PER_SAMPLE) // must be int

// the reads can only be equally spaced if the interval between them is a whole number of RTOS ticks
static_assert((LM35_SAMPLE_PERIOD_MS * configTICK_RATE_HZ) % (1000 * LM35_READS_PER_SAMPLE) == 0,
              "LM35_SAMPLE_PERIOD_MS / LM35_READS_PER_SAMPLE must be a whole number of RTOS ticks");

/* the fixed grid of ticks the reads are paced on */
static TickType_t last_wake_time;

void lm35_init(void)
{
    analogSetPinAttenuation(LM35_TAMB_GPIO,  LM35_ADC_ATTEN);
    analogSetPinAttenuation(LM35_TPROC_GPIO, LM35_ADC_ATTEN);

    last_wake_time = xTaskGetTickCount(); // must hold the current tick count before the first `xTaskDelayUntil()`
}

/* --- reads both LM35 sensors `LM35_READS_PER_SAMPLE` times, equally spaced over one sample period, and
       averages each one */
lm35_sample_t lm35_read_sample(void)
{
    lm35_sample_t s;
    uint32_t      tamb_mv_sum = 0, tproc_mv_sum = 0;

    s.late_reads = 0;
    for (int i = 0; i < LM35_READS_PER_SAMPLE; i++) {
        // waits for the next instant of a fixed grid of ticks; pdFALSE means that instant had already passed
        if (xTaskDelayUntil(&last_wake_time, READ_INTERVAL_TICKS) == pdFALSE)
            s.late_reads++;

        // each read comes out calibrated: the core converts it with the eFuse calibration data, or
        // with a default Vref of 1100 mV if the chip has none
        tamb_mv_sum  += analogReadMilliVolts(LM35_TAMB_GPIO);
        tproc_mv_sum += analogReadMilliVolts(LM35_TPROC_GPIO);
    }

    // the cast makes it a floating point division (an integer one would truncate), so the mean keeps its
    // fraction of a mV
    s.tamb_mv  = (float)tamb_mv_sum  / LM35_READS_PER_SAMPLE;
    s.tproc_mv = (float)tproc_mv_sum / LM35_READS_PER_SAMPLE;
    s.t_amb_c  = s.tamb_mv  / LM35_MV_PER_C;
    s.t_proc_c = s.tproc_mv / LM35_MV_PER_C;
    return s;
}
