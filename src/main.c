#include "esp_adc/adc_oneshot.h"
//#include "esp_adc/adc_cali.h"
//#include "esp_adc/adc_cali_scheme.h"

#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LM35_ADC_UNIT            ADC_UNIT_1
#define LM35_TAMB_ADC_CHANNEL    ADC_CHANNEL_6 // GPIO34 ("D34")
#define LM35_TPROC_ADC_CHANNEL   ADC_CHANNEL_7 // GPIO35 ("D35")
#define LM35_ADC_ATTEN           ADC_ATTEN_DB_2_5 // TODO: verificar/entender melhor as implicações de usar essa atenuação
#define LM35_ADC_DEFAULT_VREF_MV 1100 // only used if eFuse doesn't have calibration data
#define SAMPLE_PERIOD_MS         500

static const char *LM35_TAMB_TAG  = "LM35 Tamb  GPIO34 (\"D34\")";
static const char *LM35_TPROC_TAG = "LM35 Tproc GPIO35 (\"D35\")";




void app_main() {
    adc_oneshot_unit_handle_t adc_handle;

    // config struct for the ADC oneshot driver instance
    const adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id  = LM35_ADC_UNIT,        // unit 1
        .ulp_mode = ADC_ULP_MODE_DISABLE, // ADC ULP mode is disabled => ADC controlled by CPU
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc_handle));

    // config struct for the ADC channels that will read the outputs of both LM35
    const adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = LM35_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, LM35_TAMB_ADC_CHANNEL,  &chan_cfg));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, LM35_TPROC_ADC_CHANNEL, &chan_cfg));
    
    adc_cali_handle_t adc_cali_handle = NULL;
    // config struct for the calibration params for the LM35 output values, since both have the same atten
    const adc_cali_line_fitting_config_t cali_config = {
        .unit_id      = LM35_ADC_UNIT,
        .atten        = LM35_ADC_ATTEN,
        .bitwidth     = ADC_BITWIDTH_DEFAULT,
        .default_vref = LM35_ADC_DEFAULT_VREF_MV,
    };
    ESP_ERROR_CHECK(adc_cali_create_scheme_line_fitting(&cali_config, &adc_cali_handle));


    while (1) {
        //esp_timer_get_time() // µs since boot
        int lm35_tamb_out_raw  = 0, lm35_tproc_out_raw = 0,
            lm35_tamb_out_mv   = 0, lm35_tproc_out_mv  = 0;

        /* --- read both LM35 sensors: */
        ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, LM35_TAMB_ADC_CHANNEL,  &lm35_tamb_out_raw )); // uncalibrated value
        ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, LM35_TPROC_ADC_CHANNEL, &lm35_tproc_out_raw)); // uncalibrated value
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(adc_cali_handle,  lm35_tamb_out_raw, &lm35_tamb_out_mv ));
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(adc_cali_handle, lm35_tproc_out_raw, &lm35_tproc_out_mv));

        ESP_LOGI(LM35_TAMB_TAG,  "raw: %d | %d mV |  temp.: %f °C",   lm35_tamb_out_raw,  lm35_tamb_out_mv,  lm35_tamb_out_mv / 10.0);
        ESP_LOGI(LM35_TPROC_TAG, "raw: %d | %d mV |  temp.: %f °C\n", lm35_tproc_out_raw, lm35_tproc_out_mv, lm35_tproc_out_mv / 10.0);

        vTaskDelay(pdMS_TO_TICKS(SAMPLE_PERIOD_MS)); // does not implies that the loop exec period is = `SAMPLE_PERIOD_MS` ms
        /* FIXME:
        > `vTaskDelay()` does not therefore provide a good method of controlling the frequency of a periodic task [...]
        > See `xTaskDelayUntil()` for an alternative API function designed to facilitate fixed frequency execution.
        from `..\.platformio\packages\framework-espidf\components\freertos\FreeRTOS-Kernel\include\freertos\task.h:802-810`
        */
    }

}
