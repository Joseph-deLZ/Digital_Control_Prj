/* Closed loop (Prj2CDig), triangular phase only: the controller of main_prj2.cpp at a constant reference, with the 12 V
 * cooler on its triangular wave, to test the rejection of the triangular disturbance and how much the fan reaches the
 * ambient sensor, while the sensors are moved around between runs.
 *
 * The controller, its gains (include/prj2_ctrl_gains.h) and the CSV columns are the same as main_prj2.cpp, so
 * ensaios/5_prj2_espaco_estados/prj2_serial_logger.m logs and plots it. Only the time line changes:
 *     t <  T_WARMUP_S   R = PO, cooler at the constant duty W0: T settles at PO and the integral takes up the mean
 *                       cooling of the fan, so the triangular phase starts from rest
 *     t >= T_WARMUP_S   cooler on W0 + a triangular wave of amplitude A and period T_W, R still PO
 *     t >= T_END_S      end: heater and cooler off (T_END_S = 0 runs until the board is reset)
 *
 * CTRL_TA_FREEZE = 1 holds the Ta the controller uses at its filtered value at the start of the triangular phase, so a
 * fan that reaches the ambient sensor no longer reaches the controller; the Ta read is still logged (Ta_C), which
 * shows how much the sensor itself is disturbed.
 *
 * One CSV line is printed per sample period.
 */
#include <Arduino.h>

#include <inttypes.h>
#include <math.h> // fabsf, fmodf

#include "soc/soc.h" // APB_CLK_FREQ

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "prj2_ctrl_gains.h"

#define LM35_TAMB_GPIO       34 // GPIO34 ("D34"), ADC1 channel 6
#define LM35_TPROC_GPIO      35 // GPIO35 ("D35"), ADC1 channel 7
#define LM35_ADC_ATTEN       ADC_0db // 100 mV ~ 950 mV measurable input voltage range
                                     // https://docs.espressif.com/projects/arduino-esp32/en/latest/api/adc.html#analogsetattenuation

// sampling period of the controller, Ts = Td/2 = 2.254 s, a whole number of ms, so the reads stay on the RTOS tick grid
#define SAMPLE_PERIOD_MS     2254
static_assert(SAMPLE_PERIOD_MS == (int)(PRJ2_TS_S * 1000.0f + 0.5f),
              "SAMPLE_PERIOD_MS is not the Ts of prj2_ctrl_gains.h");
// the reads of each sample are averaged over a short window at the end of the period, as in main_prj2.cpp
#define READS_PER_SAMPLE     50
#define READ_INTERVAL_MS     20   // window of 1 s, as in the identification
#define AVG_WINDOW_MS        (READS_PER_SAMPLE * READ_INTERVAL_MS)

// the reads can only be equally spaced if every interval is a whole number of RTOS ticks
static_assert((READ_INTERVAL_MS * configTICK_RATE_HZ) % 1000 == 0,
              "READ_INTERVAL_MS must be a whole number of RTOS ticks");
static_assert(((SAMPLE_PERIOD_MS - AVG_WINDOW_MS) * configTICK_RATE_HZ) % 1000 == 0,
              "SAMPLE_PERIOD_MS - AVG_WINDOW_MS must be a whole number of RTOS ticks");
static_assert(AVG_WINDOW_MS < SAMPLE_PERIOD_MS, "the averaging window has to fit in one sample period");

#define PWM_GPIO             32 // GPIO32 ("D32")
#define PWM_CHANNEL          0  // LEDC channel
#define PWM_FREQ_HZ          1000
#define PWM_RESOLUTION_BITS  16

// freq_hz * 2**duty_resolution <= src_clk_freq: at 16 bit the frequency can't go past ~1220 Hz
static_assert((uint64_t)PWM_FREQ_HZ * (1u << PWM_RESOLUTION_BITS) <= APB_CLK_FREQ,
              "PWM_FREQ_HZ and PWM_RESOLUTION_BITS do not fit in the LEDC source clock");

/* ------------------------------------------------------------------- cooler ------------------- */
#define COOLER_PWM_GPIO            33 // GPIO33 ("D33")
// channels 2n and 2n+1 share a LEDC timer: on channel 1 the cooler would also change the heater's frequency
#define COOLER_PWM_CHANNEL         2
#define COOLER_PWM_FREQ_HZ         33 // low-frequency PWM for fans with no speed input
#define COOLER_DUTY_PERCENT        50.0f // W0: sets the speed of the fan, and so the size of the disturbance
#define COOLER_TRIANG_AMP_PERCENT  10.0f // A
// T_W = 2 pi/w0, the w0 of the observer (include/prj2_ctrl_gains.h): 64 s
#define COOLER_TRIANG_PERIOD_S     64.0f

static_assert(COOLER_DUTY_PERCENT - COOLER_TRIANG_AMP_PERCENT >= 0.0f &&
              COOLER_DUTY_PERCENT + COOLER_TRIANG_AMP_PERCENT <= 100.0f,
              "the triangular wave of the cooler has to fit in 0 ~ 100 %");
static_assert((uint64_t)COOLER_PWM_FREQ_HZ * (1u << PWM_RESOLUTION_BITS) <= APB_CLK_FREQ,
              "COOLER_PWM_FREQ_HZ and PWM_RESOLUTION_BITS do not fit in the LEDC source clock");
// the mean of the reads cancels a ripple of the fan current at the cooler PWM frequency if the averaging window holds
// whole periods of it and the read rate does not alias it to dc
static_assert((COOLER_PWM_FREQ_HZ * AVG_WINDOW_MS) % 1000 == 0 && COOLER_PWM_FREQ_HZ % (1000 / READ_INTERVAL_MS) != 0,
              "the mean of the reads does not cancel a ripple at COOLER_PWM_FREQ_HZ");

/* ------------------------------------------------------------------- time line ---------------- */
#define T_WARMUP_S           900.0f  // R = PO and the cooler at W0 until here; then the triangular wave
#define T_END_S              2700.0f // end of the test: heater and cooler off; 0 runs until the board is reset
                                     // (2700 s: 30 min of triangular wave, ~28 periods of it)

/* ------------------------------------------------------------------- controller --------------- */
#define CTRL_U_MIN           0.0f
#define CTRL_U_MAX           ((float)((1u << PWM_RESOLUTION_BITS) - 1)) // 65535, the `Sat` of the Simulink model
#define CTRL_ANTIWINDUP      1  // 0 integrates even while saturated, to show the windup
#define CTRL_OBS_W           1  // 0 does not cancel the estimated disturbance (the observer still runs), as ObsW = 0
// Ta is low-pass filtered before it is subtracted from T and R: it changes slowly, and its read noise would otherwise
// reach y and r
#define TA_FILTER_TAU_S      60.0f
#define CTRL_TA_FREEZE       0  // 1 holds the filtered Ta from the start of the triangular phase on (see the top)

/* ------------------------------------------------------------------- reference ---------------- */
#define REF_PO_C             60.0f // constant: only the triangular disturbance moves T

typedef struct {
    float z[PRJ2_NZ]; // observer: z[0..3] the plant, z[3] the estimated y; z[4..5] the sinusoid generator, We = z[4]
    float xi;         // integral of R - T, in ºC samples
} ctrl_state_t;

typedef struct {
    float u;         // control before the disturbance cancellation
    float U;         // u - We, before the saturation
    float us;        // U saturated: the duty that is applied
    float we;        // estimated disturbance cancelled in this sample (0 with CTRL_OBS_W off)
    float yhat;      // z[3], the y the observer expected in this sample
    int   saturated; // us != U
} ctrl_out_t;

// the tests the cooler runs; the value goes in the w_mode column of the CSV, as in main_prj2.cpp
typedef enum {
    COOLER_OFF        = 0,
    COOLER_CONSTANT   = 1,
    COOLER_TRIANGULAR = 2
} cooler_mode_t;

// at file scope because `setup()` and `loop()` share them
static TickType_t   last_wake_time; // the fixed grid of ticks the reads are paced on
static ctrl_state_t ctrl = { { 0.0f }, 0.0f }; // the plant starts at Ta: y = 0, the observer at rest
static float        ta_filt_c = NAN; // filtered Ta, set from the first sample
static bool         finished  = false;


/* --- one sample of the controller and the observer: r, y (deviations from Ta) and the error R - T. The same as
       main_prj2.cpp */
static ctrl_out_t ctrl_step(ctrl_state_t *st, float r, float y, float e) {
    ctrl_out_t out;

    out.u = PRJ2_NB * r + PRJ2_KI * st->xi;
    for (int i = 0; i < 4; i++)
        out.u -= PRJ2_K[i] * st->z[i];
    out.we        = CTRL_OBS_W ? st->z[4] : 0.0f;
    out.U         = out.u - out.we;
    out.us        = out.U > CTRL_U_MAX ? CTRL_U_MAX : (out.U < CTRL_U_MIN ? CTRL_U_MIN : out.U);
    out.saturated = out.us != out.U;
    out.yhat      = st->z[3];

    // xi[k] is already in u[k], so the integration of e[k] can wait until u[k] is known
    if (!CTRL_ANTIWINDUP || !out.saturated)
        st->xi += e;

    // z[k+1] = PHA z[k] + BO (Us[k] + We[k] - z[4][k]) + L (y[k] - z[3][k])
    const float innov = y - st->z[3];
    const float v     = out.us + out.we - st->z[4];
    float z_next[PRJ2_NZ];
    for (int i = 0; i < PRJ2_NZ; i++) {
        float acc = PRJ2_BO[i] * v + PRJ2_L[i] * innov;
        for (int j = 0; j < PRJ2_NZ; j++)
            acc += PRJ2_PHA[i][j] * st->z[j];
        z_next[i] = acc;
    }
    for (int i = 0; i < PRJ2_NZ; i++)
        st->z[i] = z_next[i];

    return out;
}

/* --- test the cooler runs at time `t_s` */
static cooler_mode_t cooler_mode(float t_s) {
    if (T_END_S > 0.0f && t_s >= T_END_S)
        return COOLER_OFF;
    return t_s >= T_WARMUP_S ? COOLER_TRIANGULAR : COOLER_CONSTANT;
}

/* --- duty cycle of the cooler at time `t_s`, in %, in the test `mode` */
static float cooler_duty_percent(cooler_mode_t mode, float t_s) {
    switch (mode) {
    case COOLER_CONSTANT:
        return COOLER_DUTY_PERCENT;
    case COOLER_TRIANGULAR: {
        // starts at W0 and rises first, as a sine would: |phase - 1/2| is 1/4 at the start (W0), 0 at T_W/4 (the peak,
        // W0 + A) and 1/2 at 3 T_W/4 (the valley, W0 - A)
        const float phase = fmodf((t_s - T_WARMUP_S) / COOLER_TRIANG_PERIOD_S + 0.25f, 1.0f);
        return COOLER_DUTY_PERCENT + COOLER_TRIANG_AMP_PERCENT * (1.0f - 4.0f * fabsf(phase - 0.5f));
    }
    case COOLER_OFF:
    default:
        return 0.0f;
    }
}

/* --- duty cycle in % -> counts of the PWM, rounded to the nearest count */
static uint32_t cooler_counts(float percent) {
    return (uint32_t)(percent / 100.0f * ((1u << PWM_RESOLUTION_BITS) - 1) + 0.5f);
}


void setup() {
    Serial.begin(115200); // the `monitor_speed` of platformio.ini

    analogSetPinAttenuation(LM35_TAMB_GPIO,  LM35_ADC_ATTEN); // ADC unit 1 (implied by pins); bit width = 12 by default
    analogSetPinAttenuation(LM35_TPROC_GPIO, LM35_ADC_ATTEN); // ADC unit 1 (implied by pins); bit width = 12 by default

    ledcSetup(PWM_CHANNEL, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttachPin(PWM_GPIO, PWM_CHANNEL);
    ledcWrite(PWM_CHANNEL, 0);

    ledcSetup(COOLER_PWM_CHANNEL, COOLER_PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttachPin(COOLER_PWM_GPIO, COOLER_PWM_CHANNEL);
    ledcWrite(COOLER_PWM_CHANNEL, 0);

    Serial.printf("# Prj2CDig, triangular phase only: state space + integral channel + sinusoidal disturbance observer, "
                  "Ts = %d ms, Nb = %.3f, Ki = %.4f, K = [%.4f %.4f %.4f %.4f], anti-windup %s, ObsW %s, Ta %s\n",
                  SAMPLE_PERIOD_MS, PRJ2_NB, PRJ2_KI, PRJ2_K[0], PRJ2_K[1], PRJ2_K[2], PRJ2_K[3],
                  CTRL_ANTIWINDUP ? "on" : "off", CTRL_OBS_W ? "on" : "off",
                  CTRL_TA_FREEZE ? "frozen in the triangular phase" : "filtered");
    Serial.printf("# R = %.1f C constant; cooler: %.1f %% until %.0f s, then %.1f +/- %.1f %% (%.0f s); end at %.0f s\n",
                  REF_PO_C, COOLER_DUTY_PERCENT, T_WARMUP_S, COOLER_DUTY_PERCENT, COOLER_TRIANG_AMP_PERCENT,
                  COOLER_TRIANG_PERIOD_S, T_END_S);
    Serial.printf("t_s,R_C,T_C,Ta_C,Taf_C,u,U,duty_cycle,We,yhat_C,xi,saturated,w_counts,w_mode\n");

    last_wake_time = xTaskGetTickCount(); // must hold the current tick count before the first `xTaskDelayUntil()`
}


void loop() { // one sample period per call
    if (finished) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        return;
    }

    int lm35_tamb_out_mv_sum = 0, lm35_tproc_out_mv_sum = 0,
        late_reads = 0;

    // idle until the averaging window at the end of this period
    if (xTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(SAMPLE_PERIOD_MS - AVG_WINDOW_MS)) == pdFALSE)
        late_reads++;

    for (int i = 0; i < READS_PER_SAMPLE; i++) {
        if (xTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(READ_INTERVAL_MS)) == pdFALSE)
            late_reads++;
        lm35_tamb_out_mv_sum  += analogReadMilliVolts(LM35_TAMB_GPIO);  // calibrated value
        lm35_tproc_out_mv_sum += analogReadMilliVolts(LM35_TPROC_GPIO); // calibrated value
    }

    /* --- from here to the end of the loop the code runs right after the last read of this period */

    const float t_s  = millis() / 1e3f;
    const float t_c  = (float)lm35_tproc_out_mv_sum / READS_PER_SAMPLE / 10.0f; // LM35: 10 mV/ºC
    const float ta_c = (float)lm35_tamb_out_mv_sum  / READS_PER_SAMPLE / 10.0f;

    if (T_END_S > 0.0f && t_s >= T_END_S) {
        ledcWrite(PWM_CHANNEL, 0);
        ledcWrite(COOLER_PWM_CHANNEL, 0);
        Serial.printf("# end of the test at %.2f s: heater and cooler off\n", t_s);
        finished = true;
        return;
    }

    // first-order low-pass of Ta, discretized with the exact pole exp(-Ts/tau); starts at the first read. With
    // CTRL_TA_FREEZE it stops moving once the triangular phase starts
    if (isnan(ta_filt_c))
        ta_filt_c = ta_c;
    else if (!CTRL_TA_FREEZE || t_s < T_WARMUP_S)
        ta_filt_c += (1.0f - expf(-PRJ2_TS_S / TA_FILTER_TAU_S)) * (ta_c - ta_filt_c);

    const float r_c = REF_PO_C;
    const float xi  = ctrl.xi; // xi[k], before `ctrl_step()` advances it
    const ctrl_out_t out = ctrl_step(&ctrl, r_c - ta_filt_c, t_c - ta_filt_c, r_c - t_c);
    const uint32_t duty  = (uint32_t)(out.us + 0.5f); // rounded to the nearest count
    ledcWrite(PWM_CHANNEL, duty);

    // the cooler moves on in steps of Ts, outside the averaging window, so its duty is the same over all the reads
    const cooler_mode_t w_mode   = cooler_mode(t_s);
    const uint32_t      w_counts = cooler_counts(cooler_duty_percent(w_mode, t_s));
    ledcWrite(COOLER_PWM_CHANNEL, w_counts);

    if (late_reads > 0)
        Serial.printf("# %d of %d waits were late in this sample period\n", late_reads, READS_PER_SAMPLE + 1);

    Serial.printf("%.2f,%.1f,%.2f,%.2f,%.2f,%.1f,%.1f,%" PRIu32 ",%.1f,%.3f,%.2f,%d,%" PRIu32 ",%d\n",
                  t_s, r_c, t_c, ta_c, ta_filt_c, out.u, out.U, duty, out.we, out.yhat + ta_filt_c, xi,
                  out.saturated, w_counts, w_mode);
}
