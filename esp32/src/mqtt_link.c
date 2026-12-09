#include "mqtt_link.h"
#include "backoff.h"
#include "config.h"

#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "esp_timer.h"

static const char *TAG = "mqtt_link";

// Llega por build_flags desde esp32/secrets.ini.
#ifndef MQTT_BROKER_URI
#define MQTT_BROKER_URI  "mqtt://TODO_ip_laptop:1883"
#endif

// Retenido en TOPIC_CONEXION: el broker publica el de "desconectado" (last
// will) si deja de recibir al barco por mas de 1.5 x MQTT_KEEPALIVE_S.
static const char MSG_CONECTADO[]    = "{\"conectado\":true}";
static const char MSG_DESCONECTADO[] = "{\"conectado\":false}";

static esp_mqtt_client_handle_t s_client;
static volatile bool s_connected;
static backoff_t          s_backoff;
static esp_timer_handle_t s_reintento;

static void reintentar(void *arg)
{
    (void)arg;
    // Si el cliente no esta esperando (ya conecto, o esta en un intento),
    // no hace nada.
    esp_mqtt_client_reconnect(s_client);
}

static void on_mqtt_event(void *arg, esp_event_base_t base,
                          int32_t id, void *data)
{
    (void)arg; (void)base; (void)data;
    if (id == MQTT_EVENT_CONNECTED) {
        s_connected = true;
        backoff_reset(&s_backoff);
        esp_mqtt_client_publish(s_client, TOPIC_CONEXION, MSG_CONECTADO,
                                sizeof MSG_CONECTADO - 1, 1, 1);
    } else if (id == MQTT_EVENT_DISCONNECTED) {
        // Tambien llega cuando falla un intento: cada falla espera el doble.
        s_connected = false;
        const uint32_t espera = backoff_siguiente(&s_backoff, esp_random());
        ESP_LOGW(TAG, "sin broker -> reintento en %lu ms",
                 (unsigned long)espera);
        esp_timer_stop(s_reintento);
        esp_timer_start_once(s_reintento, (uint64_t)espera * 1000);
    }
}

// Volvio el WiFi: no tiene sentido esperar el backoff del broker.
static void on_ip_event(void *arg, esp_event_base_t base,
                        int32_t id, void *data)
{
    (void)arg; (void)base; (void)id; (void)data;
    backoff_reset(&s_backoff);
    esp_timer_stop(s_reintento);
    esp_mqtt_client_reconnect(s_client);
}

bool mqtt_link_init(void)
{
    const esp_mqtt_client_config_t cfg = {
        .broker.address.uri = MQTT_BROKER_URI,
        .session.keepalive = MQTT_KEEPALIVE_S,
        .session.last_will = {
            .topic = TOPIC_CONEXION,
            .msg = MSG_DESCONECTADO,
            .msg_len = sizeof MSG_DESCONECTADO - 1,
            .qos = 1,
            .retain = 1,
        },
        // La reconexion la maneja este modulo, con backoff.
        .network.disable_auto_reconnect = true,
    };
    s_client = esp_mqtt_client_init(&cfg);
    if (!s_client) {
        ESP_LOGW(TAG, "no se pudo crear el cliente MQTT (revisar "
                      "mqtt_broker_uri en secrets.ini): sin MQTT");
        return false;
    }
    backoff_init(&s_backoff, MQTT_BACKOFF_MIN_MS, MQTT_BACKOFF_MAX_MS);
    const esp_timer_create_args_t targs = {
        .callback = reintentar, .name = "mqtt_reintento",
    };
    ESP_ERROR_CHECK(esp_timer_create(&targs, &s_reintento));
    ESP_ERROR_CHECK(esp_mqtt_client_register_event(
        s_client, ESP_EVENT_ANY_ID, on_mqtt_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, on_ip_event, NULL, NULL));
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
