// WiFi station, adaptado de las practicas 10 y 11. Cambios: hostname, power
// save reducido para bajar la latencia de los comandos, y reconexion con
// backoff exponencial (WIFI_BACKOFF_*): sin red, no reintenta sin parar.

#include <string.h>
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#include "wifi_only.h"
#include "backoff.h"
#include "config.h"

static const char *TAG = "wifi";

// Llegan por build_flags desde esp32/secrets.ini.
#ifndef WIFI_SSID
#define WIFI_SSID      "TODO_ssid"
#endif
#ifndef WIFI_PASS
#define WIFI_PASS      "TODO_password"
#endif
#ifndef WIFI_HOSTNAME
#define WIFI_HOSTNAME  "claus-qr"
#endif

static backoff_t          s_backoff;
static esp_timer_handle_t s_reintento;

static void reintentar(void *arg)
{
    (void)arg;
    esp_wifi_connect();
}

static void on_wifi_event(void *arg, esp_event_base_t base,
                          int32_t id, void *data)
{
    (void)arg; (void)base;
    switch (id) {
    case WIFI_EVENT_STA_START:
        ESP_LOGI(TAG, "STA_START -> conectando a %s", WIFI_SSID);
        esp_wifi_connect();
        break;
    case WIFI_EVENT_STA_DISCONNECTED: {
        // Tambien llega cuando falla un intento: cada falla espera el doble.
        const wifi_event_sta_disconnected_t *ev = data;
        const uint32_t espera = backoff_siguiente(&s_backoff, esp_random());
        ESP_LOGW(TAG, "desconectado (motivo %d) -> reintento en %lu ms",
                 ev ? (int)ev->reason : -1, (unsigned long)espera);
        esp_timer_stop(s_reintento);    // por si ya habia uno pendiente
        esp_timer_start_once(s_reintento, (uint64_t)espera * 1000);
        break;
    }
    default:
        break;
    }
}

static void on_ip_event(void *arg, esp_event_base_t base,
                        int32_t id, void *data)
{
    (void)arg; (void)base; (void)id;
    ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
    backoff_reset(&s_backoff);
    ESP_LOGI(TAG, "got IP " IPSTR, IP2STR(&ev->ip_info.ip));
}

bool wifi_only_start(void)
{
    // NVS hace falta aunque no haya WiFi: Bluetooth guarda ahi el emparejamiento.
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        r = nvs_flash_init();
    }
    ESP_ERROR_CHECK(r);

    if (strcmp(WIFI_SSID, "TODO_ssid") == 0) {
        ESP_LOGW(TAG, "falta esp32/secrets.ini (ver secrets.ini.example): "
                      "sin WiFi");
        return false;
    }
    backoff_init(&s_backoff, WIFI_BACKOFF_MIN_MS, WIFI_BACKOFF_MAX_MS);
    const esp_timer_create_args_t targs = {
        .callback = reintentar, .name = "wifi_reintento",
    };
    ESP_ERROR_CHECK(esp_timer_create(&targs, &s_reintento));

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *netif = esp_netif_create_default_wifi_sta();
    ESP_ERROR_CHECK(esp_netif_set_hostname(netif, WIFI_HOSTNAME));

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi_event, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, on_ip_event, NULL, NULL));

    wifi_config_t wcfg = {0};
    strncpy((char *)wcfg.sta.ssid,     WIFI_SSID, sizeof(wcfg.sta.ssid));
    strncpy((char *)wcfg.sta.password, WIFI_PASS, sizeof(wcfg.sta.password));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wcfg));
    ESP_ERROR_CHECK(esp_wifi_start());
#if CONFIG_BT_ENABLED && JOY_ENABLED
    // Con el Bluetooth en marcha el power save es obligatorio (coexistencia).
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_MIN_MODEM));
#else
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
#endif
    return true;
}
