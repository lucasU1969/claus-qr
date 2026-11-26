#include "mqtt_link.h"
#include "esp_err.h"
#include "esp_log.h"
#include <stdlib.h>

static const char *TAG = "mqtt_link";

// Llega por build_flags desde esp32/secrets.ini.
#ifndef MQTT_BROKER_URI
#define MQTT_BROKER_URI  "mqtt://TODO_ip_laptop:1883"
#endif

static esp_mqtt_client_handle_t s_client;

void mqtt_link_init(void)
{
    const esp_mqtt_client_config_t cfg = {
        .broker.address.uri = MQTT_BROKER_URI,
    };
    s_client = esp_mqtt_client_init(&cfg);
    if (!s_client) {
        ESP_LOGE(TAG, "no se pudo crear el cliente MQTT");
        abort();
    }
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
