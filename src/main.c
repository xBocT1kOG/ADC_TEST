#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/gpio.h"

static const char *TAG = "ADC_SMA_TEST";

// ================= НАСТРОЙКИ АЦП И ФИЛЬТРА =================
#define READ_INTERVAL_MS 1000
#define SMA_WINDOW 10 // Размер окна скользящей средней (настраивается)

// Каналы ADC1
#define ADC_CHAN_DIR ADC_CHANNEL_6 // GPIO 7 (Грязный сигнал)
#define ADC_CHAN_RC  ADC_CHANNEL_7 // GPIO 8 (Чистый сигнал)

// ================= НАСТРОЙКИ GPIO =================
#define LED_GREEN_PIN  GPIO_NUM_4
#define LED_YELLOW_PIN GPIO_NUM_5
#define LED_RED_PIN    GPIO_NUM_6
#define BUZZER_PIN     GPIO_NUM_15

// ================= ЛОГИКА SMA (Simple Moving Average) =================
// Структура для хранения состояния каждого отдельного фильтра
typedef struct {
    int buffer[SMA_WINDOW];
    int index;
    long sum;
    int count; // Защита для первых итераций, пока буфер не заполнится
} SMA_Filter;

// Функция инициализации фильтра
void sma_init(SMA_Filter *sma) {
    sma->index = 0;
    sma->sum = 0;
    sma->count = 0;
    for(int i = 0; i < SMA_WINDOW; i++) {
        sma->buffer[i] = 0;
    }
}

// Функция обновления значения и расчета средней
int sma_update(SMA_Filter *sma, int new_val) {
    // Вычитаем самое старое значение из суммы
    sma->sum -= sma->buffer[sma->index];
    // Записываем новое значение в буфер
    sma->buffer[sma->index] = new_val;
    // Прибавляем новое значение к сумме
    sma->sum += new_val;
    // Сдвигаем индекс по кругу (кольцевой буфер)
    sma->index = (sma->index + 1) % SMA_WINDOW;
    
    // Увеличиваем счетчик, пока не достигнем размера окна
    if (sma->count < SMA_WINDOW) {
        sma->count++;
    }
    
    return sma->sum / sma->count;
}

// ======================================================================

void app_main(void)
{
    ESP_LOGI(TAG, "Настройка пинов вывода (LED и Бузер)...");
    gpio_num_t output_pins[] = {LED_GREEN_PIN, LED_YELLOW_PIN, LED_RED_PIN, BUZZER_PIN};
    for (int i = 0; i < 4; i++) {
        gpio_reset_pin(output_pins[i]);
        gpio_set_direction(output_pins[i], GPIO_MODE_OUTPUT);
        gpio_set_level(output_pins[i], 0);
    }

    ESP_LOGI(TAG, "Инициализация ADC1...");
    adc_oneshot_unit_handle_t adc1_handle;
    adc_oneshot_unit_init_cfg_t init_config1 = {
        .unit_id = ADC_UNIT_1,
        .clk_src = ADC_DIGI_CLK_SRC_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config1, &adc1_handle));

    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CHAN_DIR, &config));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CHAN_RC, &config));

    adc_cali_handle_t adc1_cali_handle = NULL;
    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT_1,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&cali_config, &adc1_cali_handle));

    // Инициализация четырех независимых SMA-фильтров
    SMA_Filter sma_raw_dir, sma_raw_rc, sma_mv_dir, sma_mv_rc;
    sma_init(&sma_raw_dir);
    sma_init(&sma_raw_rc);
    sma_init(&sma_mv_dir);
    sma_init(&sma_mv_rc);

    ESP_LOGI(TAG, "Старт измерений с применением SMA!");

    int raw_dir, raw_rc;
    int mv_dir, mv_rc;

    while (1) {
        // --- 1. ЧТЕНИЕ И КАЛИБРОВКА (Сырые данные) ---
        ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, ADC_CHAN_DIR, &raw_dir));
        ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, ADC_CHAN_RC, &raw_rc));
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(adc1_cali_handle, raw_dir, &mv_dir));
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(adc1_cali_handle, raw_rc, &mv_rc));

        // --- 2. ТРАНСФОРМАЦИЯ ДАННЫХ (Расчет скользящей средней) ---
        int avg_raw_dir = sma_update(&sma_raw_dir, raw_dir);
        int avg_raw_rc  = sma_update(&sma_raw_rc, raw_rc);
        int avg_mv_dir  = sma_update(&sma_mv_dir, mv_dir);
        int avg_mv_rc   = sma_update(&sma_mv_rc, mv_rc);

        // --- 3. ЛОГИКА СВЕТОДИОДОВ И БУЗЕРА (Работает по текущему сырому значению) ---
        if (avg_raw_dir >= 0 && avg_raw_dir < 2000) {
            gpio_set_level(LED_GREEN_PIN, 1);
            gpio_set_level(LED_YELLOW_PIN, 0);
            gpio_set_level(LED_RED_PIN, 0);
            gpio_set_level(BUZZER_PIN, 1);
        } 
        else if (avg_raw_dir >= 2000 && avg_raw_dir < 3500) {
            gpio_set_level(LED_GREEN_PIN, 1);
            gpio_set_level(LED_YELLOW_PIN, 1);
            gpio_set_level(LED_RED_PIN, 0);
            gpio_set_level(BUZZER_PIN, 1);
        } 
        else if (avg_raw_dir >= 3500) {
            gpio_set_level(LED_GREEN_PIN, 1);
            gpio_set_level(LED_YELLOW_PIN, 1);
            gpio_set_level(LED_RED_PIN, 1);
            gpio_set_level(BUZZER_PIN, 0);
        }

        // --- 4. ВЫВОД В ТЕРМИНАЛ (Оригинал Пробел SMA) ---
        printf("Dir_Raw: %4d %4d | RC_Raw: %4d %4d || Dir_mV: %4d %4d | RC_mV: %4d %4d\n", 
               raw_dir, avg_raw_dir, 
               raw_rc, avg_raw_rc, 
               mv_dir, avg_mv_dir, 
               mv_rc, avg_mv_rc);

        vTaskDelay(pdMS_TO_TICKS(READ_INTERVAL_MS));
    }
}