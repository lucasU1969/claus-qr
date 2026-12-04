#include "bat_monitor.h"
#include "mqtt_link.h"
#include "config.h"
#include "pins.h"

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"

#define BAT_TASK_PRIO    2
#define BAT_STACK_BYTES  4096
#define LOG_EVERY_MS     10000

static const char *TAG = "bateria";

static adc_oneshot_unit_handle_t s_adc;
static adc_channel_t             s_chan;
static adc_cali_handle_t         s_cali;   // NULL: sin calibracion

static bat_status_t  s_status;
static portMUX_TYPE  s_lock = portMUX_INITIALIZER_UNLOCKED;

static bool adc_setup(void)
{
    adc_unit_t unit;
    if (adc_oneshot_io_to_channel(PIN_VBAT_SENSE, &unit, &s_chan) != ESP_OK ||
        unit != ADC_UNIT_1) {
        // El ADC2 no se puede usar junto con el WiFi.
        ESP_LOGE(TAG, "GPIO%d no es un canal del ADC1", PIN_VBAT_SENSE);
        return false;
    }

    const adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = ADC_UNIT_1 };
    if (adc_oneshot_new_unit(&unit_cfg, &s_adc) != ESP_OK) return false;

    // 12 dB: el pin admite hasta ~3.1 V.
    const adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    if (adc_oneshot_config_channel(s_adc, s_chan, &chan_cfg) != ESP_OK) {
        return false;
    }

    // Corrige la curva del ADC con lo que Espressif grabo en el eFuse.
    const adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id      = ADC_UNIT_1,
        .atten        = ADC_ATTEN_DB_12,
        .bitwidth     = ADC_BITWIDTH_12,
        .default_vref = 1100,
    };
    if (adc_cali_create_scheme_line_fitting(&cali_cfg, &s_cali) != ESP_OK) {
        s_cali = NULL;
        ESP_LOGW(TAG, "sin calibracion del ADC: la tension puede errar ~10 %%");
    }
    return true;
}

// Promedio de BAT_OVERSAMPLE lecturas, en mV del pin. -1 si fallan todas.
static int read_pin_mv(void)
{
    int sum = 0, n = 0;
    for (int i = 0; i < BAT_OVERSAMPLE; i++) {
        int raw;
        if (adc_oneshot_read(s_adc, s_chan, &raw) == ESP_OK) {
            sum += raw;
            n++;
        }
    }
    if (n == 0) return -1;
    int raw = (sum + n / 2) / n;

    int mv;
    if (s_cali && adc_cali_raw_to_voltage(s_cali, raw, &mv) == ESP_OK) {
        return mv;
    }
    return raw * 3100 / 4095;   // aproximado, sin calibrar
}

static void publish(const bat_status_t *st)
{
    esp_mqtt_client_handle_t client = mqtt_link_get_client();
    if (!client) return;

    char msg[128];
    int n = snprintf(msg, sizeof msg,
        "{\"v\":%.2f,\"pct\":%d,\"nivel\":\"%s\",\"pin_mv\":%d,\"ts_ms\":%lu}",
        st->pack_v, st->percent, bat_level_name(st->level), st->pin_mv,
        (unsigned long)pdTICKS_TO_MS(xTaskGetTickCount()));
    if (n > 0 && n < (int)sizeof msg) {
        esp_mqtt_client_publish(client, TOPIC_BAT_STATE, msg, n, 0, 0);
    }
}

static void log_status(const bat_status_t *st, bool changed)
{
    if (changed && (st->level == BAT_LOW || st->level == BAT_CRITICAL)) {
        ESP_LOGW(TAG, "BATERIA %s: %.2f V (%d %%)",
                 st->level == BAT_LOW ? "BAJA" : "CRITICA",
                 st->pack_v, st->percent);
    } else {
        ESP_LOGI(TAG, "%s %.2f V (%d %%), pin %d mV",
                 bat_level_name(st->level), st->pack_v, st->percent,
                 st->pin_mv);
    }
}

static void bat_task(void *arg)
{
    (void)arg;
    bat_state_t logic;
    bat_init(&logic);

    TickType_t last = xTaskGetTickCount();
    uint32_t last_pub = 0, last_log = 0;
    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(BAT_SAMPLE_MS));
        uint32_t now = pdTICKS_TO_MS(xTaskGetTickCount());

        int pin_mv = read_pin_mv();
        if (pin_mv < 0) continue;
        bool changed = bat_update(&logic, bat_pin_to_pack(pin_mv / 1000.0f),
                                  now);

        const bat_status_t st = {
            .valid   = true,
            .pack_v  = logic.v_filt,
            .pin_mv  = pin_mv,
            .percent = logic.level == BAT_ABSENT ? 0
                                                 : bat_percent(logic.v_filt),
            .level   = logic.level,
        };
        taskENTER_CRITICAL(&s_lock);
        s_status = st;
        taskEXIT_CRITICAL(&s_lock);

        if (changed || now - last_log >= LOG_EVERY_MS) {
            last_log = now;
            log_status(&st, changed);
        }
        if (now - last_pub >= BAT_PUBLISH_MS) {
            last_pub = now;
            publish(&st);
        }
    }
}

void bat_monitor_start(void)
{
    if (!adc_setup()) {
        ESP_LOGE(TAG, "no arranco el ADC: sin medicion de bateria");
        return;
    }
    if (xTaskCreate(bat_task, "bat", BAT_STACK_BYTES, NULL, BAT_TASK_PRIO,
                    NULL) != pdPASS) {
        ESP_LOGE(TAG, "no se pudo crear la task");
    }
}

void bat_monitor_get(bat_status_t *out)
{
    taskENTER_CRITICAL(&s_lock);
    *out = s_status;
    taskEXIT_CRITICAL(&s_lock);
}
