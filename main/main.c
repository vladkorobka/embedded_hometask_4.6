#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_adc/adc_continuous.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/uart.h"
#include "driver/uhci.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_err.h"

/* ---------- АЦП (DMA) ---------- */
#define ADC_PIN             GPIO_NUM_4
#define ADC_ATTEN           ADC_ATTEN_DB_12
#define SAMPLE_RATE_HZ      1000
#define FRAME_SAMPLES       50
#define FRAME_BYTES         (FRAME_SAMPLES * SOC_ADC_DIGI_RESULT_BYTES)
#define ADC_POOL_BYTES      (FRAME_BYTES * 8)

_Static_assert(SAMPLE_RATE_HZ >= SOC_ADC_SAMPLE_FREQ_THRES_LOW &&
               SAMPLE_RATE_HZ <= SOC_ADC_SAMPLE_FREQ_THRES_HIGH, "частота поза межами АЦП");

/* ---------- UART (DMA через UHCI) ---------- */
#define OUT_UART            UART_NUM_0
#define OUT_TX_PIN          GPIO_NUM_43
#define OUT_BAUD            115200
#define TX_BUF_COUNT        2
#define TX_BUF_SIZE         (FRAME_SAMPLES * 5 + 8)

#define STATS_PERIOD_US     1000000

static const char *TAG = "dma";

static adc_continuous_handle_t  s_adc;
static adc_cali_handle_t        s_cali;
static uhci_controller_handle_t s_uhci;
static TaskHandle_t             s_task;
static SemaphoreHandle_t        s_tx_free;
static volatile uint32_t        s_adc_ovf;

static uint8_t s_tx_buf[TX_BUF_COUNT][TX_BUF_SIZE];

static bool IRAM_ATTR on_adc_frame(adc_continuous_handle_t h, const adc_continuous_evt_data_t *e, void *u)
{
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_task, &woken);
    return woken == pdTRUE;
}

static bool IRAM_ATTR on_adc_overflow(adc_continuous_handle_t h, const adc_continuous_evt_data_t *e, void *u)
{
    s_adc_ovf++;
    return false;
}

static bool IRAM_ATTR on_uart_tx_done(uhci_controller_handle_t c, const uhci_tx_done_event_data_t *e, void *u)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_tx_free, &woken);
    return woken == pdTRUE;
}

static void adc_dma_init(void)
{
    adc_unit_t unit;
    adc_channel_t chan;
    ESP_ERROR_CHECK(adc_continuous_io_to_channel(ADC_PIN, &unit, &chan));

    adc_continuous_handle_cfg_t hcfg = {
        .max_store_buf_size = ADC_POOL_BYTES,
        .conv_frame_size = FRAME_BYTES,
    };
    ESP_ERROR_CHECK(adc_continuous_new_handle(&hcfg, &s_adc));

    adc_digi_pattern_config_t pattern = {
        .atten = ADC_ATTEN,
        .channel = chan,
        .unit = unit,
        .bit_width = SOC_ADC_DIGI_MAX_BITWIDTH,
    };
    adc_continuous_config_t cfg = {
        .pattern_num = 1,
        .adc_pattern = &pattern,
        .sample_freq_hz = SAMPLE_RATE_HZ,
        .conv_mode = ADC_CONV_SINGLE_UNIT_1,
    };
    ESP_ERROR_CHECK(adc_continuous_config(s_adc, &cfg));

    adc_continuous_evt_cbs_t cbs = {
        .on_conv_done = on_adc_frame,
        .on_pool_ovf = on_adc_overflow,
    };
    ESP_ERROR_CHECK(adc_continuous_register_event_callbacks(s_adc, &cbs, NULL));

    adc_cali_curve_fitting_config_t cal = {
        .unit_id = unit, .chan = chan, .atten = ADC_ATTEN, .bitwidth = SOC_ADC_DIGI_MAX_BITWIDTH,
    };
    if (adc_cali_create_scheme_curve_fitting(&cal, &s_cali) != ESP_OK) {
        ESP_LOGW(TAG, "калібрування недоступне - мВ будуть грубі");
        s_cali = NULL;
    }
    ESP_LOGI(TAG, "АЦП: GPIO%d (ADC%d_CH%d), %d Гц, кадр %d вибірок",
             ADC_PIN, unit + 1, chan, SAMPLE_RATE_HZ, FRAME_SAMPLES);
}

static void uart_dma_init(void)
{
    uart_config_t ucfg = {
        .baud_rate = OUT_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_param_config(OUT_UART, &ucfg));
    ESP_ERROR_CHECK(uart_set_pin(OUT_UART, OUT_TX_PIN, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    uhci_controller_config_t hcfg = {
        .uart_port = OUT_UART,
        .tx_trans_queue_depth = TX_BUF_COUNT,
        .max_transmit_size = TX_BUF_SIZE,
        .max_receive_internal_mem = 64,
        .dma_burst_size = 0,
    };
    ESP_ERROR_CHECK(uhci_new_controller(&hcfg, &s_uhci));

    uhci_event_callbacks_t cbs = { .on_tx_trans_done = on_uart_tx_done };
    ESP_ERROR_CHECK(uhci_register_event_callbacks(s_uhci, &cbs, NULL));

    s_tx_free = xSemaphoreCreateCounting(TX_BUF_COUNT, TX_BUF_COUNT);
    ESP_LOGI(TAG, "UART%d TX GPIO%d %d бод через UHCI/DMA", OUT_UART, OUT_TX_PIN, OUT_BAUD);
}

static int raw_to_mv(uint32_t raw)
{
    int mv;
    if (s_cali && adc_cali_raw_to_voltage(s_cali, (int)raw, &mv) == ESP_OK) {
        return mv;
    }
    return (int)(raw * 3100 / 4095);
}

static size_t put_line(char *p, uint32_t v)
{
    char tmp[10];
    size_t n = 0, len = 0;
    do {
        tmp[n++] = (char)('0' + v % 10);
        v /= 10;
    } while (v);
    while (n) {
        p[len++] = tmp[--n];
    }
    p[len++] = '\n';
    return len;
}

static void adc_to_uart_task(void *arg)
{
    static uint8_t               raw[FRAME_BYTES];
    static adc_continuous_data_t parsed[FRAME_SAMPLES];

    uint32_t tx_idx = 0;
    uint32_t frames = 0, samples = 0, bytes = 0, dropped = 0;
    int64_t  busy_us = 0;
    int64_t  window_start = esp_timer_get_time();

    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        uint32_t n_raw;
        while (adc_continuous_read(s_adc, raw, sizeof raw, &n_raw, 0) == ESP_OK) {
            int64_t t0 = esp_timer_get_time();

            uint32_t n = 0;
            adc_continuous_parse_data(s_adc, raw, n_raw, parsed, &n);

            if (xSemaphoreTake(s_tx_free, 0) != pdTRUE) {
                dropped++;
                continue;
            }
            char *out = (char *)s_tx_buf[tx_idx];
            size_t len = 0;
            for (uint32_t i = 0; i < n; i++) {
                if (parsed[i].valid) {
                    len += put_line(out + len, (uint32_t)raw_to_mv(parsed[i].raw_data));
                }
            }

            ESP_ERROR_CHECK(uhci_transmit(s_uhci, s_tx_buf[tx_idx], len));
            tx_idx = (tx_idx + 1) % TX_BUF_COUNT;

            frames++;
            samples += n;
            bytes += len;
            busy_us += esp_timer_get_time() - t0;
        }

        int64_t now = esp_timer_get_time();
        if (now - window_start >= STATS_PERIOD_US) {
            int64_t dt = now - window_start;
            ESP_LOGI(TAG, "%lu кадрів, %lu вибірок/с, UART %lu Б/с (%.0f%% каналу), CPU %.2f%%, "
                     "пропущено %lu, переповнень АЦП %lu",
                     (unsigned long)frames, (unsigned long)samples, (unsigned long)bytes,
                     bytes * 10.0 * 100.0 / OUT_BAUD, busy_us * 100.0 / dt,
                     (unsigned long)dropped, (unsigned long)s_adc_ovf);
            frames = samples = bytes = dropped = 0;
            busy_us = 0;
            window_start = now;
        }
    }
}

void app_main(void)
{
    uart_dma_init();
    adc_dma_init();
    xTaskCreate(adc_to_uart_task, "adc_uart", 4096, NULL, 6, &s_task);
    ESP_ERROR_CHECK(adc_continuous_start(s_adc));
}