#ifndef HEATER_H
#define HEATER_H

/*
    PWM drive of the heated load (GPIO32 -> TIP31C base), through the LEDC peripheral.
    The duty is kept in counts of the PWM scale: [0, HEATER_PWM_FULL_DUTY], where the full scale is 100%.
*/

#include <stdint.h>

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

#endif // HEATER_H
