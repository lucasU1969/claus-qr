#include "motor_cmd_subscriber.h"
#include "mqtt_link.h"
#include "motor_task.h"
#include "cmd_parser.h"

#include <string.h>
#include "esp_err.h"
#include "esp_log.h"

static const char *TAG = "motor_cmd";
static bool s_connected;

static void on_data(const esp_mqtt_event_handle_t ev)
{
    const size_t want = strlen(TOPIC_MOTOR_CMD);
    if ((size_t)ev->topic_len != want ||
        memcmp(ev->topic, TOPIC_MOTOR_CMD, want) != 0) {
        return;
    }
    // Un comando retenido es viejo: nunca debe mover el barco.
    if (ev->retain) {
        ESP_LOGW(TAG, "comando retenido ignorado");
        return;
    }
    // Un comando valido entra en un solo fragmento.
    motor_cmd_t cmd;
    if (ev->data_len != ev->total_data_len ||
        !cmd_parse(ev->data, (size_t)ev->data_len, &cmd)) {
        ESP_LOGW(TAG, "payload invalido: '%.*s'", ev->data_len, ev->data);
        return;
    }
    motor_task_apply(&cmd);
}

static void on_mqtt_event(void *arg, esp_event_base_t base,
                          int32_t id, void *data)
{
    (void)arg; (void)base;
    esp_mqtt_event_handle_t ev = data;

    switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_CONNECTED:
        s_connected = true;
        esp_mqtt_client_subscribe(ev->client, TOPIC_MOTOR_CMD, 0);
        ESP_LOGI(TAG, "conectado, sub a %s", TOPIC_MOTOR_CMD);
        break;
    case MQTT_EVENT_DISCONNECTED:
        if (s_connected) {
            s_connected = false;
            motor_task_stop_all();
            ESP_LOGW(TAG, "broker desconectado -> motores detenidos");
        }
        break;
    case MQTT_EVENT_DATA:
        on_data(ev);
        break;
    default:
        break;
    }
}

void motor_cmd_subscriber_init(void)
{
    ESP_ERROR_CHECK(esp_mqtt_client_register_event(
        mqtt_link_get_client(), ESP_EVENT_ANY_ID, on_mqtt_event, NULL));
}
