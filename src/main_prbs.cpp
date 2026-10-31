#include <Arduino.h>

#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "prbs_levels_2.h"

#define LM35_TAMB_GPIO       34 // GPIO34 ("D34"), ADC1 channel 6
#define LM35_TPROC_GPIO      35 // GPIO35 ("D35"), ADC1 channel 7
#define LM35_ADC_ATTEN       ADC_0db // 100 mV ~ 950 mV measurable input voltage range
                                     // https://docs.espressif.com/projects/arduino-esp32/en/latest/api/adc.html#analogsetattenuation


#define SAMPLE_PERIOD_MS     1000
#define READS_PER_SAMPLE     50 // num of equally spaced samples from each sensor read every `SAMPLE_PERIOD_MS`
#define READ_INTERVAL_TICKS  (pdMS_TO_TICKS(SAMPLE_PERIOD_MS) / READS_PER_SAMPLE) // must be int

#define PWM_GPIO             32    // GPIO32 ("D32")
#define PWM_CHANNEL          0     // LEDC channel
#define PWM_FREQ_HZ          1000
#define PWM_RESOLUTION_BITS  16
#define PWM_PREHEAT_DUTY     PRBS_LOW_LEVEL // held for `PRBS_START_TIME_S` before the PRBS starts

#define PRBS_START_TIME_S    (10 * 60) // time before PRBS starts
#define PRBS_END_HOLD_TIME_S (10 * 60) // time the last level is held after the PRBS ends; then the heater is turned off

#define PRBS_SAMPLE_COUNT    (PRBS_LEVEL_COUNT * PRBS_HOLD_SAMPLES) // samples whose duty the PRBS sets
#define HEATER_OFF_SAMPLE    (PRBS_SAMPLE_COUNT + PRBS_END_HOLD_TIME_S * 1000 / SAMPLE_PERIOD_MS) // counted like `sample_idx`

// the reads can only be equally spaced if the interval between them is a whole number of RTOS ticks
static_assert((SAMPLE_PERIOD_MS * configTICK_RATE_HZ) % (1000 * READS_PER_SAMPLE) == 0,
              "SAMPLE_PERIOD_MS / READS_PER_SAMPLE must be a whole number of RTOS ticks");

// at file scope because `setup()` and `loop()` share it: the fixed grid of ticks the reads are paced on
static TickType_t last_wake_time;


void setup() {
    Serial.begin(115200); // the `monitor_speed` of platformio.ini

    analogSetPinAttenuation(LM35_TAMB_GPIO,  LM35_ADC_ATTEN); // ADC unit 1 (implied by pins); bit width = 12 by default
    analogSetPinAttenuation(LM35_TPROC_GPIO, LM35_ADC_ATTEN); // ADC unit 1 (implied by pins); bit width = 12 by default

    ledcSetup(PWM_CHANNEL, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttachPin(PWM_GPIO, PWM_CHANNEL);
    ledcWrite(PWM_CHANNEL, PWM_PREHEAT_DUTY); // starts heating the load

    Serial.printf("t_s,prbs_state,duty_counts,duty_pct,T_C,Ta_C,dT_C\n");

    last_wake_time = xTaskGetTickCount(); // must hold the current tick count before the first `xTaskDelayUntil()`
}


void loop() { // one sample period per call
    static uint32_t sample_idx   = 0;
    static int      prbs_started = 0;

    uint32_t lm35_tamb_out_mv_sum = 0, lm35_tproc_out_mv_sum = 0;
    int      late_reads = 0;

    /* --- read both LM35 sensors `READS_PER_SAMPLE` times, equally spaced over one sample period: */
    for (int i = 0; i < READS_PER_SAMPLE; i++) {
        // waits for the next instant of a fixed grid of ticks; pdFALSE means that instant had already passed
        if (xTaskDelayUntil(&last_wake_time, READ_INTERVAL_TICKS) == pdFALSE)
            late_reads++;

        /* --- read both LM35 sensors */
        lm35_tamb_out_mv_sum  += analogReadMilliVolts(LM35_TAMB_GPIO);  // calibrated value
        lm35_tproc_out_mv_sum += analogReadMilliVolts(LM35_TPROC_GPIO); // calibrated value
    }

    /* --- from here to the end of the loop the code runs between the last read of this period and the first
           read of the next one, so it must take less than one read interval, or that next read will be late: */

    // rounded to the nearest mV
    // TODO: verificar novamente a necessidade de `+ READS_PER_SAMPLE / 2`
    const uint32_t  lm35_tamb_out_mv = ( lm35_tamb_out_mv_sum + READS_PER_SAMPLE / 2) / READS_PER_SAMPLE;
    const uint32_t lm35_tproc_out_mv = (lm35_tproc_out_mv_sum + READS_PER_SAMPLE / 2) / READS_PER_SAMPLE;

    if (late_reads > 0)
        Serial.printf("# W sampling: %d of %d reads were late in this sample period\n", late_reads, READS_PER_SAMPLE);

    const uint32_t duty = ledcRead(PWM_CHANNEL);

    // "--" whenever no level of the PRBS is on the output: the preheat before it, and the heater off at the
    // end. The last level, held for `PRBS_END_HOLD_TIME_S` after the sequence, is still the PRBS acting
    const int   prbs_acting = prbs_started && sample_idx < HEATER_OFF_SAMPLE;
    const char *prbs_state  = !prbs_acting ? "--" : (duty == PRBS_HIGH_LEVEL ? "PRBS_HIGH" : "PRBS_LOW");
    Serial.printf("%.1f,%s,%" PRIu32 ",%.3f,%f,%f,%f\n",
                  millis() / 1e3,
                  prbs_state,
                  duty,
                  100.0 * duty / (1u << PWM_RESOLUTION_BITS),
                  lm35_tproc_out_mv / 10.0,
                   lm35_tamb_out_mv / 10.0,
                  lm35_tproc_out_mv / 10.0 - lm35_tamb_out_mv / 10.0
                );

    if (!prbs_started) {
        if (millis() >= PRBS_START_TIME_S * 1000UL) {
            prbs_started = 1;
            ledcWrite(PWM_CHANNEL, prbs_levels[0]);
            Serial.printf("# I PWM GPIO32 (\"D32\"): preheat over with T - Ta = %.1f C, the PRBS sets the duty from the next sample on\n",
                          lm35_tproc_out_mv / 10.0 - lm35_tamb_out_mv / 10.0);
        }
        return;
    }

    // after the last level nothing is written for `PRBS_END_HOLD_TIME_S`, so the duty stays at it; then the heater
    // is turned off for good
    sample_idx++;
    const uint32_t level_idx = sample_idx / PRBS_HOLD_SAMPLES;
    if (sample_idx % PRBS_HOLD_SAMPLES == 0 && level_idx < PRBS_LEVEL_COUNT)
        ledcWrite(PWM_CHANNEL, prbs_levels[level_idx]);

    if (sample_idx == HEATER_OFF_SAMPLE) {
        ledcWrite(PWM_CHANNEL, 0);
        Serial.printf("# I PWM GPIO32 (\"D32\"): last PRBS level held for %d s after the PRBS, the heater is off from the next sample on\n",
                      PRBS_END_HOLD_TIME_S);
    }
}
