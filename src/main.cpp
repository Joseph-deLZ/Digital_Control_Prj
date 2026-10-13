#include <Arduino.h>

#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "prbs_levels.h"

#define LM35_TAMB_GPIO       34 // GPIO34 ("D34"), ADC1 channel 6
#define LM35_TPROC_GPIO      35 // GPIO35 ("D35"), ADC1 channel 7
#define LM35_ADC_ATTEN       ADC_2_5db // TODO: verificar/entender melhor as implicações de usar essa atenuação

#define SAMPLE_PERIOD_MS     1000
#define READS_PER_SAMPLE     50 // num of equally spaced samples from each sensor read every `SAMPLE_PERIOD_MS`
#define READ_INTERVAL_TICKS  (pdMS_TO_TICKS(SAMPLE_PERIOD_MS) / READS_PER_SAMPLE) // must be int

#define PWM_GPIO             32    // GPIO32 ("D32")
#define PWM_CHANNEL          0     // LEDC channel
#define PWM_FREQ_HZ          1000
#define PWM_RESOLUTION_BITS  16
#define PWM_PREHEAT_DUTY     11480 // ~17.52%, held until the load reaches PRBS_START_TEMP_C

#define PRBS_START_TEMP_C    54.0

// the reads can only be equally spaced if the interval between them is a whole number of RTOS ticks
static_assert((SAMPLE_PERIOD_MS * configTICK_RATE_HZ) % (1000 * READS_PER_SAMPLE) == 0,
              "SAMPLE_PERIOD_MS / READS_PER_SAMPLE must be a whole number of RTOS ticks");

// at file scope because `setup()` and `loop()` share it: the fixed grid of ticks the reads are paced on
static TickType_t last_wake_time;




static void duty_to_bin(uint32_t duty, char out[PWM_RESOLUTION_BITS + 1]) {
    for (int i = 0; i < PWM_RESOLUTION_BITS; i++)
        out[i] = ((duty >> (PWM_RESOLUTION_BITS - 1 - i)) & 1) ? '1' : '0';
    out[PWM_RESOLUTION_BITS] = '\0';
}


void setup() {
    Serial.begin(115200); // the `monitor_speed` of platformio.ini

    analogSetPinAttenuation(LM35_TAMB_GPIO,  LM35_ADC_ATTEN); // ADC unit 1 (implied by pins); bit width = 12 by default
    analogSetPinAttenuation(LM35_TPROC_GPIO, LM35_ADC_ATTEN); // ADC unit 1 (implied by pins); bit width = 12 by default

    ledcSetup(PWM_CHANNEL, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttachPin(PWM_GPIO, PWM_CHANNEL);
    ledcWrite(PWM_CHANNEL, PWM_PREHEAT_DUTY);

    Serial.printf("t_s,prbs_state,duty_counts,duty_bin,duty_pct,T_C,Ta_C,dT_C\n");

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

    char duty_bin[PWM_RESOLUTION_BITS + 1];
    duty_to_bin(duty, duty_bin);
    const char *prbs_state = !prbs_started ? "--" : (duty == PRBS_HIGH_LEVEL ? "PRBS_HIGH" : "PRBS_LOW");
    Serial.printf("%.1f,%s,%" PRIu32 ",%s,%.3f,%f,%f,%f\n",
                  millis() / 1e3,
                  prbs_state,
                  duty,
                  duty_bin,
                  100.0 * duty / (1u << PWM_RESOLUTION_BITS),
                  lm35_tproc_out_mv / 10.0,
                   lm35_tamb_out_mv / 10.0,
                  lm35_tproc_out_mv / 10.0 - lm35_tamb_out_mv / 10.0
                );

    if (!prbs_started) {
        if (lm35_tproc_out_mv / 10.0 >= PRBS_START_TEMP_C) {
            prbs_started = 1;
            ledcWrite(PWM_CHANNEL, prbs_levels[0]);
            Serial.printf("# I PWM GPIO32 (\"D32\"): the load reached %.1f C, the PRBS sets the duty from the next sample on\n",
                          lm35_tproc_out_mv / 10.0);
        }
        return;
    }

    // after the last level nothing is written, so the duty stays at it
    sample_idx++;
    const uint32_t level_idx = sample_idx / PRBS_HOLD_SAMPLES;
    if (sample_idx % PRBS_HOLD_SAMPLES == 0 && level_idx < PRBS_LEVEL_COUNT)
        ledcWrite(PWM_CHANNEL, prbs_levels[level_idx]);
}
