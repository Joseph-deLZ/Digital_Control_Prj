/* Cooler amplitude test: which center W0 and amplitude A of the cooler's triangular wave (period T_W = 64 s) move the
 * temperature of the load by +/- 1 ºC around the operating point. That (W0, A) is the disturbance the controllers of
 * Prj2 have to reject, and the size compared with the other setups. The fan is not linear (it cools far less than in
 * proportion at low duty), so the effect of the same A depends on W0, and the test sweeps both.
 *
 * The disturbance is measured on the plant alone, with no controller acting on it. For each W0 of COOLER_W0S:
 *     hold    closed loop: the PI of main.cpp (Prj1) holds T at REF_PO_C, with the cooler constant at W0, for T_HOLD_S
 *             (T_FIRST_HOLD_S for the first W0, which starts cold); the mean duty of the heater over the last T_MEAN_S
 *             is kept. That mean against W0 is the static cooling curve of the fan.
 *     steps   open loop: heater fixed at that mean duty; the cooler runs W0 +/- A for STEP_PERIODS periods of T_W, for
 *             each A of COOLER_AMPS (skipped if W0 +/- A does not fit in 0 ~ 100 %)
 * then heater and cooler off. Each hold restarts the PI from the duty the heater had, so it does not jump. Each step
 * starts the wave at W0, rising; its first periods are the transient towards the periodic regime, and
 * ensaios/4_prj2_amplitude_cooler/cooler_amp_logger.m fits the last ones.
 *
 * Safety: above T_MAX_C the heater is turned off for the rest of the test.
 *
 * One CSV line is printed per sample period, with the same sensors, ADC set-up, averaging and Ts as main_prj2.cpp.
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

// Ts = Td/2 = 2.254 s, as main.cpp and main_prj2.cpp: the PI of the hold phase was designed for it
#define SAMPLE_PERIOD_MS     2254
#define READS_PER_SAMPLE     50
#define READ_INTERVAL_MS     20   // averaging window of 1 s at the end of the period
#define AVG_WINDOW_MS        (READS_PER_SAMPLE * READ_INTERVAL_MS)

static_assert((READ_INTERVAL_MS * configTICK_RATE_HZ) % 1000 == 0,
              "READ_INTERVAL_MS must be a whole number of RTOS ticks");
static_assert(((SAMPLE_PERIOD_MS - AVG_WINDOW_MS) * configTICK_RATE_HZ) % 1000 == 0,
              "SAMPLE_PERIOD_MS - AVG_WINDOW_MS must be a whole number of RTOS ticks");
static_assert(AVG_WINDOW_MS < SAMPLE_PERIOD_MS, "the averaging window has to fit in one sample period");

#define PWM_GPIO             32 // GPIO32 ("D32")
#define PWM_CHANNEL          0  // LEDC channel
#define PWM_FREQ_HZ          1000
#define PWM_RESOLUTION_BITS  16
#define PWM_MAX              ((float)((1u << PWM_RESOLUTION_BITS) - 1)) // 65535

static_assert((uint64_t)PWM_FREQ_HZ * (1u << PWM_RESOLUTION_BITS) <= APB_CLK_FREQ,
              "PWM_FREQ_HZ and PWM_RESOLUTION_BITS do not fit in the LEDC source clock");

/* ------------------------------------------------------------------- cooler ------------------- */
#define COOLER_PWM_GPIO      33 // GPIO33 ("D33")
#define COOLER_PWM_CHANNEL   2  // channels 2n and 2n+1 share a LEDC timer: channel 1 would change the heater's frequency
#define COOLER_PWM_FREQ_HZ   33 // low-frequency PWM for fans with no speed input
#define COOLER_PERIOD_S      64.0f // T_W = 2 pi/w0, w0 = 0.098 rad/s
// centers W0 of the wave, in % of duty, in the order they run, and the amplitudes A tried at each of them
#ifdef COOLER_AMP_SHORT
// short check of a new position of the cooler (env cooler_amp_w50, ~46 min): the hold at W0 = 0 is the heater duty
// with no cooler, the one at 50 % the duty with it, and their ratio is how much the cooler at 50 % lowers the gain of
// the plant (0.51 at the position of the tests up to 03/12); the A of 0 % (W0 - A < 0) are skipped
static const float COOLER_W0S[]  = { 0.0f, 50.0f };
#else
static const float COOLER_W0S[]  = { 20.0f, 35.0f, 50.0f, 65.0f, 80.0f };
#endif
static const float COOLER_AMPS[] = { 5.0f, 10.0f, 20.0f };
#define N_W0                 ((int)(sizeof(COOLER_W0S) / sizeof(COOLER_W0S[0])))
#define N_AMPS               ((int)(sizeof(COOLER_AMPS) / sizeof(COOLER_AMPS[0])))
#define STEP_PERIODS         5     // periods of the wave per step: the logger fits the last 3

static_assert((COOLER_PWM_FREQ_HZ * AVG_WINDOW_MS) % 1000 == 0 && COOLER_PWM_FREQ_HZ % (1000 / READ_INTERVAL_MS) != 0,
              "the mean of the reads does not cancel a ripple at COOLER_PWM_FREQ_HZ");

/* ------------------------------------------------------------------- time line ---------------- */
#define T_FIRST_HOLD_S       1200.0f // closed loop at REF_PO_C for the first W0: the load starts at Ta
#define T_HOLD_S             600.0f  // closed loop at REF_PO_C for the next W0s
#define T_MEAN_S             300.0f  // the last part of each hold whose mean heater duty is kept
#define T_STEP_S             (STEP_PERIODS * COOLER_PERIOD_S)
#define T_MAX_C              85.0f   // safety: heater off above this

static_assert(T_MEAN_S < T_HOLD_S && T_MEAN_S < T_FIRST_HOLD_S, "the mean has to fit in the hold");

/* ------------------------------------------------------------------- PI of the hold phases ----- */
// the discrete PI of Prj1 (main.cpp): u = KP e + I, I += KI_TS e only while not saturated; e in ºC, u in counts
#define REF_PO_C             60.0f
#define CTRL_KP              1550.0f
#define CTRL_KI_TS           (1550.0f * (1.0f - 0.89f)) // 170.5

typedef enum {
    PHASE_HOLD  = 0,
    PHASE_STEPS = 1
} phase_t;

// one segment of the time line: a hold, or a step of one A at one W0
typedef struct {
    float   t0, t1;   // s, start and end
    phase_t phase;
    int     block;    // index of the W0
    int     step;     // index of the A in the block (-1 in a hold)
    float   w0, amp;  // % of duty
} segment_t;

#define MAX_SEGMENTS         (N_W0 * (1 + N_AMPS))
static segment_t segments[MAX_SEGMENTS];
static int       n_segments = 0;
static float     t_end_s    = 0.0f;

static TickType_t last_wake_time;
static int        cur_seg     = -1;    // segment of the previous sample
static float      integral    = 0.0f;  // I of the PI
static double     duty_sum    = 0.0;   // heater duty summed over the last T_MEAN_S of the current hold
static uint32_t   duty_n      = 0;
static float      duty_hold   = 0.0f;  // the mean duty kept for the steps of the current W0
static float      duty_last   = 0.0f;  // the duty applied in the previous sample
static bool       finished    = false;
static bool       overheated  = false;


/* --- builds the time line: for each W0, a hold and the steps of the A that fit in 0 ~ 100 % */
static void build_time_line(void) {
    float t = 0.0f;
    for (int b = 0; b < N_W0; b++) {
        const float hold = b == 0 ? T_FIRST_HOLD_S : T_HOLD_S;
        segments[n_segments++] = (segment_t){ t, t + hold, PHASE_HOLD, b, -1, COOLER_W0S[b], 0.0f };
        t += hold;
        for (int k = 0; k < N_AMPS; k++) {
            if (COOLER_W0S[b] - COOLER_AMPS[k] < 0.0f || COOLER_W0S[b] + COOLER_AMPS[k] > 100.0f)
                continue;
            segments[n_segments++] = (segment_t){ t, t + T_STEP_S, PHASE_STEPS, b, k, COOLER_W0S[b], COOLER_AMPS[k] };
            t += T_STEP_S;
        }
    }
    t_end_s = t;
}

/* --- segment that holds time `t_s`, or -1 past the end */
static int segment_at(float t_s) {
    for (int i = 0; i < n_segments; i++)
        if (t_s >= segments[i].t0 && t_s < segments[i].t1)
            return i;
    return -1;
}

/* --- duty cycle of the cooler, in %, at time `t_s` in the step `s`: starts at W0 and rises first, as a sine would */
static float cooler_wave_percent(const segment_t *s, float t_s) {
    const float phase = fmodf((t_s - s->t0) / COOLER_PERIOD_S + 0.25f, 1.0f);
    return s->w0 + s->amp * (1.0f - 4.0f * fabsf(phase - 0.5f));
}

// duty in % -> counts, clipped to 0 ~ 100 %
static uint32_t percent_to_counts(float percent) {
    if (percent < 0.0f)   percent = 0.0f;
    if (percent > 100.0f) percent = 100.0f;
    return (uint32_t)(percent / 100.0f * PWM_MAX + 0.5f);
}


void setup() {
    Serial.begin(115200);

    analogSetPinAttenuation(LM35_TAMB_GPIO,  LM35_ADC_ATTEN);
    analogSetPinAttenuation(LM35_TPROC_GPIO, LM35_ADC_ATTEN);

    ledcSetup(PWM_CHANNEL, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttachPin(PWM_GPIO, PWM_CHANNEL);
    ledcWrite(PWM_CHANNEL, 0);

    ledcSetup(COOLER_PWM_CHANNEL, COOLER_PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttachPin(COOLER_PWM_GPIO, COOLER_PWM_CHANNEL);
    ledcWrite(COOLER_PWM_CHANNEL, 0);

    build_time_line();

    Serial.printf("# cooler amplitude test: for each W0, hold at %.1f C with the PI of Prj1 (KP = %.1f, KI*Ts = %.2f, "
                  "Ts = %d ms) and the cooler at W0 (%.0f s the first time, then %.0f s; mean duty of the last %.0f s "
                  "kept), then open loop with the cooler on W0 +/- A (%.0f s), %d periods per A\n",
                  REF_PO_C, CTRL_KP, CTRL_KI_TS, SAMPLE_PERIOD_MS, T_FIRST_HOLD_S, T_HOLD_S, T_MEAN_S,
                  COOLER_PERIOD_S, STEP_PERIODS);
    Serial.printf("# W0 [%%] =");
    for (int b = 0; b < N_W0; b++)
        Serial.printf(" %.1f", COOLER_W0S[b]);
    Serial.printf("; A [%%] =");
    for (int k = 0; k < N_AMPS; k++)
        Serial.printf(" %.1f", COOLER_AMPS[k]);
    Serial.printf("; %d segments; end at %.0f s; heater off above %.0f C\n", n_segments, t_end_s, T_MAX_C);
    Serial.printf("t_s,phase,block,step,W0_pct,A_pct,R_C,T_C,Ta_C,duty_cycle,w_counts\n");

    last_wake_time = xTaskGetTickCount();
}


void loop() { // one sample period per call
    if (finished) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        return;
    }

    int tamb_mv_sum = 0, tproc_mv_sum = 0, late_reads = 0;

    if (xTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(SAMPLE_PERIOD_MS - AVG_WINDOW_MS)) == pdFALSE)
        late_reads++;
    for (int i = 0; i < READS_PER_SAMPLE; i++) {
        if (xTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(READ_INTERVAL_MS)) == pdFALSE)
            late_reads++;
        tamb_mv_sum  += analogReadMilliVolts(LM35_TAMB_GPIO);
        tproc_mv_sum += analogReadMilliVolts(LM35_TPROC_GPIO);
    }

    const float t_s  = millis() / 1e3f;
    const float t_c  = (float)tproc_mv_sum / READS_PER_SAMPLE / 10.0f; // LM35: 10 mV/ºC
    const float ta_c = (float)tamb_mv_sum  / READS_PER_SAMPLE / 10.0f;

    const int seg = segment_at(t_s);
    if (seg < 0) {
        ledcWrite(PWM_CHANNEL, 0);
        ledcWrite(COOLER_PWM_CHANNEL, 0);
        Serial.printf("# end of the test at %.2f s: heater and cooler off\n", t_s);
        finished = true;
        return;
    }
    const segment_t *s = &segments[seg];

    if (!overheated && t_c > T_MAX_C) {
        overheated = true;
        Serial.printf("# T = %.2f C above %.0f C at %.2f s: heater off for the rest of the test\n", t_c, T_MAX_C, t_s);
    }

    // entering a segment
    if (seg != cur_seg) {
        if (cur_seg >= 0 && segments[cur_seg].phase == PHASE_HOLD && duty_n > 0)   // the static curve, live
            Serial.printf("# end of hold %d: W0 = %.1f %%, mean heater duty of the last %.0f s = %.2f %%\n",
                          segments[cur_seg].block, segments[cur_seg].w0, T_MEAN_S,
                          100.0f * (float)(duty_sum / duty_n) / PWM_MAX);
        if (s->phase == PHASE_HOLD) {
            integral = duty_last;   // the PI starts from the duty the heater had: no jump
            duty_sum = 0.0;
            duty_n   = 0;
            Serial.printf("# hold %d from %.2f s: closed loop at %.1f C, cooler at %.1f %%\n", s->block, t_s, REF_PO_C,
                          s->w0);
        } else if (cur_seg < 0 || segments[cur_seg].phase == PHASE_HOLD) {
            duty_hold = duty_n > 0 ? (float)(duty_sum / duty_n) : duty_last;
            Serial.printf("# W0 = %.1f %%: heater fixed at %.0f counts (%.2f %%), the mean of %" PRIu32
                          " samples\n", s->w0, duty_hold, 100.0f * duty_hold / PWM_MAX, duty_n);
        }
        cur_seg = seg;
    }

    float duty, w_pct;
    if (s->phase == PHASE_HOLD) {
        // closed loop: PI with anti-windup, cooler constant at W0
        const float e = REF_PO_C - t_c;
        const float u = CTRL_KP * e + integral;
        duty = u > PWM_MAX ? PWM_MAX : (u < 0.0f ? 0.0f : u);
        if (duty == u)
            integral += CTRL_KI_TS * e;
        if (t_s >= s->t1 - T_MEAN_S) {
            duty_sum += duty;
            duty_n++;
        }
        w_pct = s->w0;
    } else {
        // open loop: heater fixed at the mean duty of the end of the hold, cooler on the triangle of the step
        duty  = duty_hold;
        w_pct = cooler_wave_percent(s, t_s);
    }
    if (overheated)
        duty = 0.0f;
    duty_last = duty;

    const uint32_t duty_counts = (uint32_t)(duty + 0.5f);
    const uint32_t w_counts    = percent_to_counts(w_pct);
    ledcWrite(PWM_CHANNEL, duty_counts);
    ledcWrite(COOLER_PWM_CHANNEL, w_counts);

    if (late_reads > 0)
        Serial.printf("# %d of %d waits were late in this sample period\n", late_reads, READS_PER_SAMPLE + 1);

    Serial.printf("%.2f,%d,%d,%d,%.1f,%.1f,%.1f,%.2f,%.2f,%" PRIu32 ",%" PRIu32 "\n",
                  t_s, (int)s->phase, s->block, s->step, s->w0, s->amp, REF_PO_C, t_c, ta_c, duty_counts, w_counts);
}
