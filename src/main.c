#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/gpio.h" // Подключаем библиотеку для работы с пинами

static const char *TAG = "ADC_TEST";

// ================= НАСТРОЙКИ АЦП =================
// Интервал опроса в миллисекундах.
#define READ_INTERVAL_MS 100

// Каналы ADC1
#define ADC_CHAN_DIR ADC_CHANNEL_6 // GPIO 7 (Грязный сигнал)
#define ADC_CHAN_RC  ADC_CHANNEL_7 // GPIO 8 (Чистый сигнал)

// ================= НАСТРОЙКИ GPIO =================
#define LED_GREEN_PIN  GPIO_NUM_4
#define LED_YELLOW_PIN GPIO_NUM_5
#define LED_RED_PIN    GPIO_NUM_6
#define BUZZER_PIN     GPIO_NUM_15
// ==================================================

void app_main(void)
{
    ESP_LOGI(TAG, "Настройка пинов вывода (LED и Бузер)...");
    
    // Массив с нашими пинами для быстрой инициализации
    gpio_num_t output_pins[] = {LED_GREEN_PIN, LED_YELLOW_PIN, LED_RED_PIN, BUZZER_PIN};
    
    for (int i = 0; i < 4; i++) {
        gpio_reset_pin(output_pins[i]); // Сброс пина в дефолтное состояние
        gpio_set_direction(output_pins[i], GPIO_MODE_OUTPUT); // Установка на выход
        gpio_set_level(output_pins[i], 0); // Выключаем всё при старте
    }

    ESP_LOGI(TAG, "Инициализация ADC1...");

    // 1. Настройка модуля ADC1
    adc_oneshot_unit_handle_t adc1_handle;
    adc_oneshot_unit_init_cfg_t init_config1 = {
        .unit_id = ADC_UNIT_1,
        .clk_src = ADC_DIGI_CLK_SRC_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config1, &adc1_handle));

    // 2. Настройка каналов (Аттенюатор 12 дБ)
    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CHAN_DIR, &config));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CHAN_RC, &config));

    // 3. Настройка калибровки
    adc_cali_handle_t adc1_cali_handle = NULL;
    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT_1,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&cali_config, &adc1_cali_handle));

    ESP_LOGI(TAG, "Старт измерений!");

    int raw_dir, raw_rc;
    int mv_dir, mv_rc;

    while (1) {
        // --- ЧТЕНИЕ И КАЛИБРОВКА ---
        ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, ADC_CHAN_DIR, &raw_dir));
        ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, ADC_CHAN_RC, &raw_rc));
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(adc1_cali_handle, raw_dir, &mv_dir));
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(adc1_cali_handle, raw_rc, &mv_rc));

        // --- ЛОГИКА СВЕТОДИОДОВ И БУЗЕРА ---
        if (raw_dir >= 0 && raw_dir < 2000) {
            gpio_set_level(LED_GREEN_PIN, 1);
            gpio_set_level(LED_YELLOW_PIN, 0);
            gpio_set_level(LED_RED_PIN, 0);
            gpio_set_level(BUZZER_PIN, 1);
        } 
        else if (raw_dir >= 2000 && raw_dir < 3500) {
            gpio_set_level(LED_GREEN_PIN, 1);
            gpio_set_level(LED_YELLOW_PIN, 1);
            gpio_set_level(LED_RED_PIN, 0);
            gpio_set_level(BUZZER_PIN, 1);
        } 
        else if (raw_dir >= 3500) {
            gpio_set_level(LED_GREEN_PIN, 1);
            gpio_set_level(LED_YELLOW_PIN, 1);
            gpio_set_level(LED_RED_PIN, 1);
            gpio_set_level(BUZZER_PIN, 0);
        }

        // --- ВЫВОД В ОДНУ СТРОКУ ---
        // Форматирование %4d заставляет консоль выделять ровно 4 символа на число.
        // Благодаря этому цифры не будут "прыгать" влево-вправо при изменении разрядности (например, с 999 на 1000).
        printf("Dir_Raw: %4d | RC_Raw: %4d || Dir_mV: %4d | RC_mV: %4d\n", 
               raw_dir, raw_rc, mv_dir, mv_rc);

        vTaskDelay(pdMS_TO_TICKS(READ_INTERVAL_MS));
    }
}