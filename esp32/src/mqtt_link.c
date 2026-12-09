#include "mqtt_link.h"
#include "esp_err.h"
#include "esp_log.h"

static const char *TAG = "mqtt_link";

// Llega por build_flags desde esp32/secrets.ini.
#ifndef MQTT_BROKER_URI
#define MQTT_BROKER_URI  "mqtt://TODO_ip_laptop:1883"
#endif

static esp_mqtt_client_handle_t s_client;
static volatile bool s_connected;

static void on_mqtt_event(void *arg, esp_event_base_t base,
                          int32_t id, void *data)
{
    (void)arg; (void)base; (void)data;
    if (id == MQTT_EVENT_CONNECTED) {
        s_connected = true;
    } else if (id == MQTT_EVENT_DISCONNECTED) {
        s_connected = false;
    }
}

bool mqtt_link_init(void)
{
    const esp_mqtt_client_config_t cfg = {
        .broker.address.uri = MQTT_BROKER_URI,
    };
    s_client = esp_mqtt_client_init(&cfg);
    if (!s_client) {
        ESP_LOGW(TAG, "no se pudo crear el cliente MQTT (revisar "
                      "mqtt_broker_uri en secrets.ini): sin MQTT");
        return false;
    }
    ESP_ERROR_CHECK(esp_mqtt_client_register_event(
        s_client, ESP_EVENT_ANY_ID, on_mqtt_event, NULL));
    return true;
}

bool mqtt_link_publish(const char *topic, const char *msg, int len)
{
    if (!s_client || !s_connected) return false;
    return esp_mqtt_client_publish(s_client, topic, msg, len, 0, 0) >= 0;
}

bool mqtt_link_publish_retained(const char *topic, const char *msg, int len)
{
    if (!s_client || !s_connected) return false;
    return esp_mqtt_client_publish(s_client, topic, msg, len, 0, 1) >= 0;
}

bool mqtt_link_connected(void)
{
    return s_client && s_connected;
}

void mqtt_link_start(void)
{
    ESP_ERROR_CHECK(esp_mqtt_client_start(s_client));
    ESP_LOGI(TAG, "cliente MQTT iniciado -> %s", MQTT_BROKER_URI);
}

esp_mqtt_client_handle_t mqtt_link_get_client(void)
{
    return s_client;
}
