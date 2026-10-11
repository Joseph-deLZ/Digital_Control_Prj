#ifndef LM35_H
#define LM35_H

/*
    The two LM35 sensors, ambient (Ta) and load (T). Each one is read many times per sample period,
    on a fixed grid of RTOS ticks, and averaged.
*/

#include <stdint.h>

#define LM35_TAMB_GPIO        34 // GPIO34 ("D34"), ADC1 channel 6
#define LM35_TPROC_GPIO       35 // GPIO35 ("D35"), ADC1 channel 7
#define LM35_MV_PER_C         10.0f // the LM35 outputs 10 mV/°C

#define LM35_SAMPLE_PERIOD_MS 1000 // Ti of the lab script
#define LM35_READS_PER_SAMPLE 50   // num of equally spaced reads from each sensor every `LM35_SAMPLE_PERIOD_MS`

/* one sample period: both sensors averaged over LM35_READS_PER_SAMPLE reads */
struct lm35_sample_t {
    uint32_t tamb_mv;
    uint32_t tproc_mv;
    float    t_amb_c;
    float    t_proc_c;
    int      late_reads; // reads whose instant had already passed when the task got to them
};

void          lm35_init(void);        // call it last in `setup()`: it also starts the grid the reads are paced on
lm35_sample_t lm35_read_sample(void); // blocks for one sample period

#endif // LM35_H
