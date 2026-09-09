#include "esp_adc/adc_oneshot.h"
//#include "esp_adc/adc_cali.h"
//#include "esp_adc/adc_cali_scheme.h"

#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LM35_ADC_UNIT    ADC_UNIT_1
#define LM35_ADC_CHANNEL ADC_CHANNEL_6 /* GPIO34 ("D34") */
#define LM35_ADC_ATTEN   ADC_ATTEN_DB_2_5 // TODO: verificar/entender melhor as implicações de usar essa atenuação
#define SAMPLE_PERIOD_MS 500

static const char *LM35_TEMP_AMB_TAG = "LM35 Tamb GPIO34 (\"D34\")";

// TODO: verificar o tempo de conversão do ADC da esp32


void app_main() {
    adc_oneshot_unit_handle_t adc_handle;

    // config struct for the ADC oneshot driver instance
    const adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id  = LM35_ADC_UNIT,        // unit 1
        .ulp_mode = ADC_ULP_MODE_DISABLE, // ADC ULP mode is disabled => ADC controlled by CPU
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc_handle));

    // struct to config ADC channel to measure analog signals
    const adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = LM35_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, LM35_ADC_CHANNEL, &chan_cfg));

    adc_cali_handle_t adc_cali_handle = NULL;
    // struct to config calibration params for the LM35 output values
    const adc_cali_line_fitting_config_t cali_config = {
        .unit_id      = LM35_ADC_UNIT,
        .atten        = LM35_ADC_ATTEN,
        .bitwidth     = ADC_BITWIDTH_DEFAULT,
        .default_vref = 1100, // only used if eFuse doesn't have calibration data
        // TODO: ver se posso comentar linha acima, caso tenha dados de calibração no eFuse
        // caso mantenha a linha, poderia simplesmente substituir `1100` por `..._DEFAULT_VREF` (`adc_cali_scheme_line_fitting_check_efuse()`)
    };
    ESP_ERROR_CHECK(adc_cali_create_scheme_line_fitting(&cali_config, &adc_cali_handle));
    // FIXME: verify the need for `adc_cali_delete_scheme_line_fitting(adc_cali_handle)`


    while (1) {
        int lm35_out_raw = 0,
            lm35_out_mv  = 0;

        ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, LM35_ADC_CHANNEL, &lm35_out_raw)); // uncalibrated value
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(adc_cali_handle, lm35_out_raw, &lm35_out_mv));

        //
        /* --- 2. le os sensores: y[k] ---------------------------------- */
        /*
        int adc_a = 0, adc_b = 0;
        ESP_ERROR_CHECK(adc_oneshot_read(s_adc, SENSOR_A_CH, &adc_a));
        ESP_ERROR_CHECK(adc_oneshot_read(s_adc, SENSOR_B_CH, &adc_b));
        */

        ESP_LOGI(LM35_TEMP_AMB_TAG, "raw: %d | %d mV |  temp amb: %f °C", lm35_out_raw, lm35_out_mv, lm35_out_mv / 10.0);
        vTaskDelay(pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    }

}
