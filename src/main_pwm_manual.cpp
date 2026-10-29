/* Open loop: the heater is held at a duty cycle set by hand, for as long as the board runs, and both LM35 sensors are
 * logged. The temperatures are worked out as in main_for_temp_tests.cpp.
 *
 * The duty starts at HEATER_DUTY_COUNTS. A line sent over the serial port with a whole number of counts of the PWM,
 * from 0 to 65535 (e.g. "11580\n"; "\r\n" ends a line too), sets the heater to it at the end of the sample period it
 * arrives in, and a comment line confirms it; any other line is reported and changes nothing.
 *
 * Serial output: CSV, one line per sample period. Every other line starts with '#'.
 */
#include <Arduino.h>

#include <inttypes.h> // PRIu32

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LM35_TAMB_GPIO       34 // GPIO34 ("D34"), ADC1 channel 6
#define LM35_TPROC_GPIO      35 // GPIO35 ("D35"), ADC1 channel 7
#define LM35_ADC_ATTEN       ADC_0db // 100 mV ~ 950 mV measurable input voltage range
                                     // https://docs.espressif.com/projects/arduino-esp32/en/latest/api/adc.html#analogsetattenuation

// one sample per second, as in main_pwm.cpp: the mean of READS_PER_SAMPLE reads, one every READ_INTERVAL_MS
#define READS_PER_SAMPLE     50
#define READ_INTERVAL_MS     20

// the reads can only be equally spaced if every interval is a whole number of RTOS ticks
static_assert((READ_INTERVAL_MS * configTICK_RATE_HZ) % 1000 == 0,
              "READ_INTERVAL_MS must be a whole number of RTOS ticks");

#define PWM_GPIO             32 // GPIO32 ("D32")
#define PWM_CHANNEL          0  // LEDC channel
#define PWM_FREQ_HZ          1000
#define PWM_RESOLUTION_BITS  16
#define PWM_MAX_COUNTS       ((1u << PWM_RESOLUTION_BITS) - 1) // 65535 = 100 %

// the duty the heater starts at, in counts of the 16 bit PWM: set it here, by hand. A duty sent over the serial port
// replaces it while the board runs
#define HEATER_DUTY_COUNTS   11580 // ~17.7 %

static_assert(HEATER_DUTY_COUNTS <= PWM_MAX_COUNTS, "the heater duty has to fit in the PWM scale");

// the longest line read whole as a duty: "65535" takes 5 characters, and a longer line is turned down anyway
#define DUTY_LINE_MAX        15

// at file scope because `setup()` and `loop()` share them
static TickType_t last_wake_time;                   // the fixed grid of ticks the reads are paced on
static uint32_t   heater_duty = HEATER_DUTY_COUNTS; // the duty the heater is held at, in counts


/* --- duty in counts -> % of the PWM scale */
static float duty_pct(uint32_t counts) {
    return 100.0f * counts / PWM_MAX_COUNTS;
}

/* --- one line received -> duty in counts. True, with `*counts` set, only for a whole number from 0 to
       PWM_MAX_COUNTS written in digits alone */
static bool parse_duty(const char *line, uint32_t *counts) {
    uint32_t value = 0;

    if (*line == '\0')
        return false;
    for (; *line != '\0'; line++) {
        if (*line < '0' || *line > '9')
            return false;
        value = 10 * value + (uint32_t)(*line - '0');
        if (value > PWM_MAX_COUNTS) // also keeps a long run of digits from overflowing
            return false;
    }
    *counts = value;
    return true;
}

/* --- takes the lines that have arrived over the serial port, without waiting for more: a line with a duty sets the
       heater to it, and is confirmed; any other is reported. The start of a line not ended yet is kept for the next
       call */
static void read_duty_lines(void) {
    static char line[DUTY_LINE_MAX + 1];
    static int  len      = 0;     // characters in `line`
    static bool too_long = false; // the line went on past DUTY_LINE_MAX characters, which were dropped

    while (Serial.available() > 0) {
        const int c = Serial.read();
        if (c != '\n' && c != '\r') {
            if (len < DUTY_LINE_MAX)
                line[len++] = (char)c;
            else
                too_long = true;
            continue;
        }

        // the end of a line. A terminal ends them in "\r\n", which leaves an empty line between the two: skipped
        line[len] = '\0';
        uint32_t counts;
        if (!too_long && parse_duty(line, &counts)) {
            heater_duty = counts;
            ledcWrite(PWM_CHANNEL, heater_duty);
            Serial.printf("# duty: heater set to %" PRIu32 " counts (%.1f %%)\n", heater_duty, duty_pct(heater_duty));
        } else if (len > 0) {
            Serial.printf("# W duty: \"%s%s\" is not a duty in counts, 0 to %u; the heater stays at %" PRIu32 " counts\n",
                          line, too_long ? "..." : "", PWM_MAX_COUNTS, heater_duty);
        }
        len      = 0;
        too_long = false;
    }
}


void setup() {
    Serial.begin(115200); // the `monitor_speed` of platformio.ini

    analogSetPinAttenuation(LM35_TAMB_GPIO,  LM35_ADC_ATTEN); // ADC unit 1 (implied by pins); bit width = 12 by default
    analogSetPinAttenuation(LM35_TPROC_GPIO, LM35_ADC_ATTEN); // ADC unit 1 (implied by pins); bit width = 12 by default

    // the heater goes to its duty right away; from then on, only a duty sent over the serial port changes it
    ledcSetup(PWM_CHANNEL, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttachPin(PWM_GPIO, PWM_CHANNEL);
    ledcWrite(PWM_CHANNEL, heater_duty);

    Serial.printf("# open loop: heater held at %" PRIu32 " counts (%.1f %%); a line with a duty in counts, 0 to %u, "
                  "changes it\n", heater_duty, duty_pct(heater_duty), PWM_MAX_COUNTS);
    Serial.printf("t_s,duty_counts,T_C,Ta_C\n");

    last_wake_time = xTaskGetTickCount(); // must hold the current tick count before the first `xTaskDelayUntil()`
}


void loop() { // one sample period per call
    int lm35_tamb_out_mv_sum = 0, lm35_tproc_out_mv_sum = 0,
        late_reads = 0;

    /* --- read both LM35 sensors `READS_PER_SAMPLE` times, equally spaced over one sample period: */
    for (int i = 0; i < READS_PER_SAMPLE; i++) {
        // waits for the next instant of a fixed grid of ticks; pdFALSE means that instant had already passed
        if (xTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(READ_INTERVAL_MS)) == pdFALSE)
            late_reads++;

        lm35_tamb_out_mv_sum  += analogReadMilliVolts(LM35_TAMB_GPIO);  // calibrated value
        lm35_tproc_out_mv_sum += analogReadMilliVolts(LM35_TPROC_GPIO); // calibrated value
    }

    /* --- from here to the end of the loop the code runs between the last read of this period and the first
           read of the next one, so it must take less than one read interval, or that next read will be late: */

    // a duty sent during this period waits in the RX buffer of the serial driver (256 bytes by default,
    // HardwareSerial.cpp) and takes effect here, between two periods: all the reads of a period see one duty, and
    // the heater is held at the duty of a CSV line from its t until the next line's
    read_duty_lines();

    // the cast makes it a floating point division (int / int would truncate), so the mean keeps its fraction of a mV
    const float  lm35_tamb_out_mv = (float)lm35_tamb_out_mv_sum  / READS_PER_SAMPLE;
    const float lm35_tproc_out_mv = (float)lm35_tproc_out_mv_sum / READS_PER_SAMPLE;

    const float t_s  = millis() / 1e3f;
    const float y_c  = lm35_tproc_out_mv / 10.0f;
    const float ta_c = lm35_tamb_out_mv  / 10.0f;

    if (late_reads > 0)
        Serial.printf("# W sampling: %d of %d reads were late in this sample period\n", late_reads, READS_PER_SAMPLE);

    Serial.printf("%.2f,%" PRIu32 ",%.2f,%.2f\n", t_s, heater_duty, y_c, ta_c);
}
