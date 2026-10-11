#include "lm35.h"

#include <Arduino.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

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

    // rounded to the nearest mV
    s.tamb_mv  = (tamb_mv_sum  + LM35_READS_PER_SAMPLE / 2) / LM35_READS_PER_SAMPLE;
    s.tproc_mv = (tproc_mv_sum + LM35_READS_PER_SAMPLE / 2) / LM35_READS_PER_SAMPLE;
    s.t_amb_c  = (float)s.tamb_mv  / LM35_MV_PER_C;
    s.t_proc_c = (float)s.tproc_mv / LM35_MV_PER_C;
    return s;
}
