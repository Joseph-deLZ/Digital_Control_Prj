/* Closed loop: discrete anti-windup PI control of the heated load (Prj1CDig, part 8), under the three disturbances
 * of a 12 V cooler, in turn: none, constant and triangular.
 *
 * The controller was designed in the z plane on the ZOH model of the plant (sim/Prj1CDig, part 6):
 *     C(z) = KD (z - C_ZERO)/(z - 1),   Ts ~= Td/2
 * and is run in the parallel form with a Forward Euler integrator, the same as Prj1CDig_d.slx (part 7):
 *     u[k]   = KP e[k] + I[k]
 *     I[k+1] = I[k] + KI_TS e[k]      only while the actuator is not saturated (anti-windup)
 * with KP = KD and KI_TS = KI*Ts = KD (1 - C_ZERO). e is in °C and u in counts of the 16 bit PWM, the
 * scale the plant model was identified in.
 *
 * The reference is a square wave around the operating point, as in the Simulink model. The cooler runs one test per
 * period of it, in the order of COOLER_SEQUENCE: off, no disturbance; a constant duty cycle W0; and W(t) = W0 + a
 * triangular wave of amplitude A and period T_W. Then the sequence starts over, for as long as the test runs.
 *
 * The cooler's PWM drives the transistor that switches the fan's 12 V supply. A fan with no speed input (2-wire,
 * and most 3-wire ones) is run like this, open loop, with low-frequency PWM:
 * https://www.analog.com/en/resources/analog-dialogue/articles/how-to-control-fan-speed.html
 * Its duty cycle is updated once per sample period, with the heater's.
 *
 * One CSV line is printed per sample period; its last two columns are the cooler's duty and test.
 */
#include <Arduino.h>

#include <inttypes.h>
#include <math.h> // fabsf, fmodf

#include "soc/soc.h" // APB_CLK_FREQ

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LM35_TAMB_GPIO       34 // GPIO34 ("D34"), ADC1 channel 6
#define LM35_TPROC_GPIO      35 // GPIO35 ("D35"), ADC1 channel 7
#define LM35_ADC_ATTEN       ADC_0db // 100 mV ~ 950 mV measurable input voltage range
                                     // https://docs.espressif.com/projects/arduino-esp32/en/latest/api/adc.html#analogsetattenuation

// sampling period of the controller, Ts. The design used Ts = Td/2 = 4.508/2 = 2.254 s (model identified on
// 2026-11-02), a whole number of ms, so the reads stay on the RTOS tick grid
#define SAMPLE_PERIOD_MS     2254
// the reads of each sample are averaged over a short window at the end of the period, not over the whole
// period: averaging over all of Ts delays the measurement by ~Ts/2, which the design does not account for
// and which raises the overshoot. Over the window the delay is ~half of it, small next to Td
#define READS_PER_SAMPLE     50
#define READ_INTERVAL_MS     20   // window of 1 s, the same as in the identification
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

// the LEDC timer divides its source clock by `freq_hz`, and the duty resolution has to fit in that
// quotient: freq_hz * 2**duty_resolution <= src_clk_freq. The fastest source on the esp32 is the
// 80 MHz APB clock, so at 16 bit the frequency can't go past ~1220 Hz
static_assert((uint64_t)PWM_FREQ_HZ * (1u << PWM_RESOLUTION_BITS) <= APB_CLK_FREQ,
              "PWM_FREQ_HZ and PWM_RESOLUTION_BITS do not fit in the LEDC source clock");

/* ------------------------------------------------------------------- cooler ------------------- */
#define COOLER_PWM_GPIO            33 // GPIO33 ("D33")
// the Arduino core runs channels 2n and 2n+1 on the same LEDC timer (timer = channel/2 % 4, esp32-hal-ledc.c),
// and `ledcSetup()` reconfigures that timer: on channel 1 the cooler would also change the heater's frequency
// and resolution
#define COOLER_PWM_CHANNEL         2
// low-frequency PWM, "typically 33Hz" for fans with no speed input (MAX31740 datasheet):
// https://www.analog.com/media/en/technical-documentation/data-sheets/MAX31740.pdf
#define COOLER_PWM_FREQ_HZ         33
// W(t) = W0 + a triangular wave of amplitude A and period T_W: the duty cycle goes from W0 - A to W0 + A
#define COOLER_DUTY_PERCENT        50.0f // W0, the duty of the constant test: sets the speed of the fan, and so the
                                         // size of the disturbance
#define COOLER_TRIANG_AMP_PERCENT  25.0f // A
// T_W, the period of the cooler disturbance of Prj1CDig.slx (block Ref2, w0 = 0.0982 rad/s): ~28 samples
#define COOLER_TRIANG_PERIOD_S     64.0f

static_assert(COOLER_DUTY_PERCENT - COOLER_TRIANG_AMP_PERCENT >= 0.0f &&
              COOLER_DUTY_PERCENT + COOLER_TRIANG_AMP_PERCENT <= 100.0f,
              "the triangular wave of the cooler has to fit in 0 ~ 100 %");
// same limit as the heater PWM
static_assert((uint64_t)COOLER_PWM_FREQ_HZ * (1u << PWM_RESOLUTION_BITS) <= APB_CLK_FREQ,
              "COOLER_PWM_FREQ_HZ and PWM_RESOLUTION_BITS do not fit in the LEDC source clock");
// the fan current may couple a ripple at the cooler PWM frequency into the LM35 reads. The mean of the reads
// cancels it if the averaging window holds whole periods of it and the read rate does not alias it to dc
static_assert((COOLER_PWM_FREQ_HZ * AVG_WINDOW_MS) % 1000 == 0 && COOLER_PWM_FREQ_HZ % (1000 / READ_INTERVAL_MS) != 0,
              "the mean of the reads does not cancel a ripple at COOLER_PWM_FREQ_HZ");

/* ------------------------------------------------------------------- controller --------------- */
// C(z) = KD (z - C_ZERO)/(z - 1), design of part 6c: Mp ~ 18 %, Tp ~ 29 s
#define CTRL_KD              1550.0f
#define CTRL_C_ZERO          0.89f
#define CTRL_KP              CTRL_KD                       // counts / °C
#define CTRL_KI_TS           (CTRL_KD * (1.0f - CTRL_C_ZERO)) // counts / °C per sample (KI*Ts = 170.5)
#define CTRL_U_MIN           0.0f
#define CTRL_U_MAX           ((float)((1u << PWM_RESOLUTION_BITS) - 1)) // 65535, the `Sat` of the Simulink model
#define CTRL_ANTIWINDUP      1  // 0 integrates even while saturated, to show the windup

/* ------------------------------------------------------------------- reference ---------------- */
// square wave R = PO +/- REF_AMP_C, starting at the low level, as Ref4 of Prj1CDig.slx
#define REF_PO_C             60.0f
#define REF_AMP_C            5.0f
#define REF_PERIOD_S         800

typedef struct {
    float integral; // I[k], in PWM counts
} pi_state_t;

typedef struct {
    float u;         // u[k] before the saturation
    float us;        // u[k] saturated: the duty that is applied
    int   saturated; // us != u
} pi_out_t;

// the tests the cooler runs. The value goes in the w_mode column of the CSV and names the test there, whatever the
// order they run in
typedef enum {
    COOLER_OFF        = 0, // W = 0, no disturbance
    COOLER_CONSTANT   = 1, // W = W0
    COOLER_TRIANGULAR = 2  // W = W0 + the triangular wave
} cooler_mode_t;

// the order the tests run in, one per period of the reference from t = 0, starting over after the last one
static const cooler_mode_t COOLER_SEQUENCE[] = { COOLER_OFF, COOLER_CONSTANT, COOLER_TRIANGULAR };

// at file scope because `setup()` and `loop()` share them
static TickType_t last_wake_time; // the fixed grid of ticks the reads are paced on
static pi_state_t pi = { 0.0f };  // starts empty, as the integrator of the Simulink model


/* --- one sample of the anti-windup PI: e[k] -> u[k], and I[k] -> I[k+1] */
static pi_out_t pi_step(pi_state_t *st, float e) {
    pi_out_t out;
    out.u  = CTRL_KP * e + st->integral;
    out.us = out.u > CTRL_U_MAX ? CTRL_U_MAX : (out.u < CTRL_U_MIN ? CTRL_U_MIN : out.u);
    out.saturated = out.us != out.u;

    // Forward Euler: u[k] only depends on the integral of the past errors, so the decision of integrating
    // e[k] can be taken after u[k] is known
    if (!CTRL_ANTIWINDUP || !out.saturated)
        st->integral += CTRL_KI_TS * e;

    return out;
}

/* --- square wave reference at time `t_s` */
static float reference_c(float t_s) {
    const uint32_t half_periods = (uint32_t)(t_s / (REF_PERIOD_S / 2.0f));
    return half_periods % 2 == 0 ? REF_PO_C - REF_AMP_C : REF_PO_C + REF_AMP_C;
}

/* --- test the cooler runs at time `t_s`. It is taken from the same `t_s` as the reference, so it changes in the
       sample the reference goes back to its low level */
static cooler_mode_t cooler_mode(float t_s) {
    const uint32_t periods = (uint32_t)(t_s / REF_PERIOD_S);
    return COOLER_SEQUENCE[periods % (sizeof COOLER_SEQUENCE / sizeof COOLER_SEQUENCE[0])];
}

/* --- duty cycle of the cooler at time `t_s`, in %, in the test `mode` */
static float cooler_duty_percent(cooler_mode_t mode, float t_s) {
    switch (mode) {
    case COOLER_CONSTANT:
        return COOLER_DUTY_PERCENT;
    case COOLER_TRIANGULAR: {
        // the wave starts at W0 with the test, at the start of a period of the reference, and rises first, as a
        // sine would. The phase is shifted by 1/4 of a period, so that |phase - 1/2| is 1/4 at the start (W0), 0 at
        // T_W/4 (the peak, W0 + A) and 1/2 at 3 T_W/4 (the valley, W0 - A)
        const float t_test_s = fmodf(t_s, REF_PERIOD_S);
        const float phase    = fmodf(t_test_s / COOLER_TRIANG_PERIOD_S + 0.25f, 1.0f);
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

    // the heater PWM is set up first and left off; the controller sets it from the first sample on
    ledcSetup(PWM_CHANNEL, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttachPin(PWM_GPIO, PWM_CHANNEL);
    ledcWrite(PWM_CHANNEL, 0);

    // the cooler starts in the first test before the first sample, and follows the sequence from the first sample on
    ledcSetup(COOLER_PWM_CHANNEL, COOLER_PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttachPin(COOLER_PWM_GPIO, COOLER_PWM_CHANNEL);
    ledcWrite(COOLER_PWM_CHANNEL, cooler_counts(cooler_duty_percent(cooler_mode(0.0f), 0.0f)));

    Serial.printf("# PI anti-windup: C(z) = %.1f (z - %.3f)/(z - 1), Ts = %d ms, KP = %.1f, KI*Ts = %.2f, anti-windup %s\n",
                  CTRL_KD, CTRL_C_ZERO, SAMPLE_PERIOD_MS, CTRL_KP, CTRL_KI_TS, CTRL_ANTIWINDUP ? "on" : "off");
    Serial.printf("# cooler: %d Hz PWM; w_mode %d = off, %d = constant %.1f %%, %d = triangular %.1f +/- %.1f %%, "
                  "period %.1f s; one mode per %d s period of R\n",
                  COOLER_PWM_FREQ_HZ, COOLER_OFF, COOLER_CONSTANT, COOLER_DUTY_PERCENT, COOLER_TRIANGULAR,
                  COOLER_DUTY_PERCENT, COOLER_TRIANG_AMP_PERCENT, COOLER_TRIANG_PERIOD_S, REF_PERIOD_S);
    Serial.printf("t_s,R_C,T_C,Ta_C,e_C,u,duty_cycle,I,saturated,w_counts,w_mode\n");

    last_wake_time = xTaskGetTickCount(); // must hold the current tick count before the first `xTaskDelayUntil()`
}


void loop() { // one sample period per call
    int lm35_tamb_out_mv_sum = 0, lm35_tproc_out_mv_sum = 0,
        late_reads = 0;

    // idle until the averaging window at the end of this period
    if (xTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(SAMPLE_PERIOD_MS - AVG_WINDOW_MS)) == pdFALSE)
        late_reads++;

    /* --- read both LM35 sensors `READS_PER_SAMPLE` times, equally spaced over the averaging window: */
    for (int i = 0; i < READS_PER_SAMPLE; i++) {
        // waits for the next instant of a fixed grid of ticks; pdFALSE means that instant had already passed
        if (xTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(READ_INTERVAL_MS)) == pdFALSE)
            late_reads++;

        /* --- read both LM35 sensors */
        lm35_tamb_out_mv_sum  += analogReadMilliVolts(LM35_TAMB_GPIO);  // calibrated value
        lm35_tproc_out_mv_sum += analogReadMilliVolts(LM35_TPROC_GPIO); // calibrated value
    }

    /* --- from here to the end of the loop the code runs right after the last read of this period, so the
           duty is updated ~immediately after the sample (the computation delay is negligible next to Ts): */

    // the cast makes it a floating point division (int / int would truncate), so the mean keeps its fraction of a mV
    const float  lm35_tamb_out_mv = (float)lm35_tamb_out_mv_sum  / READS_PER_SAMPLE;
    const float lm35_tproc_out_mv = (float)lm35_tproc_out_mv_sum / READS_PER_SAMPLE;

    const float t_s  = millis() / 1e3f;
    const float r_c  = reference_c(t_s);
    const float y_c  = lm35_tproc_out_mv / 10.0f; // LM35: 10 mV/°C
    const float ta_c = lm35_tamb_out_mv  / 10.0f;
    const float e_c  = r_c - y_c;

    const float    integral = pi.integral; // I[k], before `pi_step()` advances it
    const pi_out_t out      = pi_step(&pi, e_c);
    const uint32_t duty     = (uint32_t)(out.us + 0.5f); // rounded to the nearest count
    ledcWrite(PWM_CHANNEL, duty);

    // the cooler moves on in steps of Ts, outside the averaging window, so its duty is the same over all the reads
    // of a sample; the CSV line holds the duty applied until the next sample
    const cooler_mode_t w_mode   = cooler_mode(t_s);
    const uint32_t      w_counts = cooler_counts(cooler_duty_percent(w_mode, t_s));
    ledcWrite(COOLER_PWM_CHANNEL, w_counts);

    if (late_reads > 0)
        Serial.printf("# W sampling: %d of %d waits were late in this sample period\n", late_reads, READS_PER_SAMPLE + 1);

    Serial.printf("%.2f,%.1f,%.2f,%.2f,%.2f,%.1f,%" PRIu32 ",%.1f,%d,%" PRIu32 ",%d\n",
                  t_s, r_c, y_c, ta_c, e_c, out.u, duty, integral, out.saturated, w_counts, w_mode);
}
