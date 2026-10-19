#include <Arduino.h>

#include "soc/soc.h" // APB_CLK_FREQ

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LM35_TAMB_GPIO           34 // GPIO34 ("D34"), ADC1 channel 6
#define LM35_TPROC_GPIO          35 // GPIO35 ("D35"), ADC1 channel 7
#define LM35_ADC_ATTEN           ADC_0db // 100 mV ~ 950 mV measurable input voltage range
                                         // https://docs.espressif.com/projects/arduino-esp32/en/latest/api/adc.html#analogsetattenuation
#define SAMPLE_PERIOD_MS         1000
#define READS_PER_SAMPLE         50 // num of equally spaced samples from each sensor read every `SAMPLE_PERIOD_MS`
#define READ_INTERVAL_TICKS      (pdMS_TO_TICKS(SAMPLE_PERIOD_MS) / READS_PER_SAMPLE) // must be int

#define PWM_GPIO                 32 // GPIO32 ("D32")
#define PWM_CHANNEL              0  // LEDC channel
#define PWM_FREQ_HZ              1000
#define PWM_RESOLUTION_BITS      16

// the reads can only be equally spaced if the interval between them is a whole number of RTOS ticks
static_assert((SAMPLE_PERIOD_MS * configTICK_RATE_HZ) % (1000 * READS_PER_SAMPLE) == 0,
              "SAMPLE_PERIOD_MS / READS_PER_SAMPLE must be a whole number of RTOS ticks");

// the LEDC timer divides its source clock by `freq_hz`, and the duty resolution has to fit in that
// quotient: freq_hz * 2**duty_resolution <= src_clk_freq. The fastest source on the esp32 is the
// 80 MHz APB clock, so at 16 bit the frequency can't go past ~1220 Hz
static_assert((uint64_t)PWM_FREQ_HZ * (1u << PWM_RESOLUTION_BITS) <= APB_CLK_FREQ,
              "PWM_FREQ_HZ and PWM_RESOLUTION_BITS do not fit in the LEDC source clock");

// the Arduino core turns ESP_LOGx into its own log_x, which prints nothing at the default CORE_DEBUG_LEVEL, so
// the log lines are printed here in the ESP-IDF format: "<level> (<ms since boot>) <tag>: <message>"
#define LOG_LINE(level, tag, fmt, ...) Serial.printf(level " (%lu) %s: " fmt "\n", millis(), tag, ##__VA_ARGS__)

static const char *LM35_TAMB_TAG  = "LM35 Tamb  GPIO34 (\"D34\")";
static const char *LM35_TPROC_TAG = "LM35 Tproc GPIO35 (\"D35\")";
static const char *SAMPLING_TAG   = "sampling";

// at file scope because `setup()` and `loop()` share it: the fixed grid of ticks the reads are paced on
static TickType_t last_wake_time;




void setup() {
    Serial.begin(115200); // the `monitor_speed` of platformio.ini

    analogSetPinAttenuation(LM35_TAMB_GPIO,  LM35_ADC_ATTEN); // ADC unit 1 (implied by pins); bit width = 12 by default
    analogSetPinAttenuation(LM35_TPROC_GPIO, LM35_ADC_ATTEN); // ADC unit 1 (implied by pins); bit width = 12 by default

    // the heater PWM is set up first and left off
    ledcSetup(PWM_CHANNEL, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttachPin(PWM_GPIO, PWM_CHANNEL);
    ledcWrite(PWM_CHANNEL, 0); // starts heating the load

    //Serial.printf("t_s,u,T_C,Ta_C,dT_C\n");

    last_wake_time = xTaskGetTickCount(); // must hold the current tick count before the first `xTaskDelayUntil()`
}


void loop() { // one sample period per call
    int lm35_tamb_out_mv_sum = 0, lm35_tproc_out_mv_sum = 0,
        late_reads = 0;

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

    // the cast makes it a floating point division (int / int would truncate), so the mean keeps its fraction
    // of a mV. At 0 dB the conversion is linear, so converting each read and then averaging matches averaging
    // the raw reads and converting once, up to the rounding of each read to a whole mV
    const double  lm35_tamb_out_mv = (double)lm35_tamb_out_mv_sum  / READS_PER_SAMPLE;
    const double lm35_tproc_out_mv = (double)lm35_tproc_out_mv_sum / READS_PER_SAMPLE;

    //if (late_reads > 0)
    //    LOG_LINE("W", SAMPLING_TAG, "%d of %d reads were late in this sample period", late_reads, READS_PER_SAMPLE);

    LOG_LINE("I", LM35_TAMB_TAG,  "%.2f mV |  temp.: %f °C",   lm35_tamb_out_mv,  lm35_tamb_out_mv / 10.0);
    LOG_LINE("I", LM35_TPROC_TAG, "%.2f mV |  temp.: %f °C\n", lm35_tproc_out_mv, lm35_tproc_out_mv / 10.0);
    //
    
}
