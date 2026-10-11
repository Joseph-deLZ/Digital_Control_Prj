#include "heater.h"

#include <Arduino.h>

#include "esp_system.h" // esp_register_shutdown_handler()
#include "soc/soc.h"    // APB_CLK_FREQ

// the LEDC timer divides its source clock by `freq_hz`, and the duty resolution has to fit in that
// quotient: freq_hz * 2**duty_resolution <= src_clk_freq. The fastest source on the esp32 is the
// 80 MHz APB clock, so at 16 bit the frequency can't go past ~1220 Hz
static_assert((uint64_t)HEATER_PWM_FREQ_HZ * HEATER_PWM_FULL_DUTY <= APB_CLK_FREQ,
              "HEATER_PWM_FREQ_HZ and HEATER_PWM_RESOLUTION do not fit in the LEDC source clock");

/* the duty in the LEDC registers, written only by `heater_off()` and `heater_set_duty()` */
static uint32_t duty_counts_now;

uint32_t heater_init(void)
{
    const uint32_t freq_hz = ledcSetup(HEATER_PWM_CHANNEL, HEATER_PWM_FREQ_HZ, HEATER_PWM_RESOLUTION);
    if (freq_hz == 0)
        return 0;
    ledcAttachPin(HEATER_PWM_GPIO, HEATER_PWM_CHANNEL);
    heater_off();

    // covers esp_restart(), the one path the IDF documents these handlers for
    if (esp_register_shutdown_handler(heater_off) != ESP_OK)
        return 0;

    return freq_hz;
}

/* --- the only way the heater is ever turned off. Safe to call at any time and more than once, and it
       deliberately checks nothing */
void heater_off(void)
{
    ledcWrite(HEATER_PWM_CHANNEL, 0); // 0% duty: the pin stays low, so the base gets no current
    duty_counts_now = 0;
}

void heater_set_duty(uint32_t duty_counts)
{
    ledcWrite(HEATER_PWM_CHANNEL, duty_counts);
    duty_counts_now = duty_counts;
}

uint32_t heater_duty(void)
{
    return duty_counts_now;
}

float heater_duty_pct(uint32_t duty_counts)
{
    return 100.0f * (float)duty_counts / (float)HEATER_PWM_FULL_DUTY;
}

/* --- the duty as HEATER_PWM_RESOLUTION binary digits, most significant first and zero padded, so the
       bit pattern reads straight off the LEDC scale and every line keeps the same width. The full scale
       itself needs one digit more, so it doesn't fit */
void heater_duty_bin(uint32_t duty_counts, char out[HEATER_PWM_RESOLUTION + 1])
{
    for (int i = 0; i < HEATER_PWM_RESOLUTION; i++)
        out[i] = ((duty_counts >> (HEATER_PWM_RESOLUTION - 1 - i)) & 1u) ? '1' : '0';
    out[HEATER_PWM_RESOLUTION] = '\0';
}
