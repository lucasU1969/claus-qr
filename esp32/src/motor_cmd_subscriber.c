#include "motor_cmd_subscriber.h"
#include "mqtt_link.h"
#include "motor_task.h"
#include "cmd_parser.h"
#include "fsm_task.h"
#include "joystick.h"

#include <string.h>
#include "esp_err.h"
#include "esp_log.h"

static const char *TAG = "motor_cmd";
static bool s_connected;

static bool topic_is(const esp_mqtt_event_handle_t ev, const char *topic)
{
    const size_t want = strlen(topic);
    return (size_t)ev->topic_len == want && memcmp(ev->topic, topic, want) == 0;
}

static void on_tune(const esp_mqtt_event_handle_t ev)
{
    motor_tune_t t;
    if (!tune_parse(ev->data, (size_t)ev->data_len, &t)) {
        ESP_LOGW(TAG, "ajuste invalido: '%.*s'", ev->data_len, ev->data);
        return;
    }
    motor_task_tune(&t);

    motor_tuning_t now;
    motor_task_get_tuning(&now);
    ESP_LOGI(TAG, "ajuste: kp=%.3f ki=%.3f i_max=%.1f tau_ref=%.0f ms "
                  "lazo=%s log=%s",
             now.pi.kp, now.pi.ki, now.pi.i_max, now.pi.tau_ref_s * 1000.0f,
             now.lazo_pedido ? "pedido" : "no", now.log ? "si" : "no");
}

static void on_fsm_cmd(const esp_mqtt_event_handle_t ev)
{
    fsm_cmd_t c;
    if (!fsm_cmd_parse(ev->data, (size_t)ev->data_len, &c)) {
        ESP_LOGW(TAG, "orden invalida: '%.*s'", ev->data_len, ev->data);
        return;
    }
    if (c.tipo == FSM_CMD_REGISTRO) {
        fsm_task_pedir_registro();
    } else if (!fsm_task_orden(c.orden, FSM_ORIGEN_MQTT)) {
        ESP_LOGW(TAG, "cola de ordenes llena: %s descartada",
                 fsm_ev_name(c.orden));
    }
}

static void on_joy_cmd(const esp_mqtt_event_handle_t ev)
{
    joy_cmd_t c;
    if (!joy_cmd_parse(ev->data, (size_t)ev->data_len, &c)) {
        ESP_LOGW(TAG, "orden de joystick invalida: '%.*s'", ev->data_len,
                 ev->data);
        return;
    }
    if (c == JOY_CMD_OLVIDAR) {
        joystick_olvidar();
    } else {
        joystick_parear();
    }
}

static void on_data(const esp_mqtt_event_handle_t ev)
{
    bool is_cmd = topic_is(ev, TOPIC_MOTOR_CMD);
    bool is_tune = topic_is(ev, TOPIC_MOTOR_TUNE);
    bool is_fsm = topic_is(ev, TOPIC_FSM_CMD);
    bool is_joy = topic_is(ev, TOPIC_JOY_CMD);
    if (!is_cmd && !is_tune && !is_fsm && !is_joy) return;

    // Un mensaje retenido es viejo: nunca debe mover el barco, cambiarle
    // las ganancias ni el modo.
    if (ev->retain) {
        ESP_LOGW(TAG, "mensaje retenido ignorado");
        return;
    }
    // Un mensaje valido entra en un solo fragmento.
    if (ev->data_len != ev->total_data_len) {
        ESP_LOGW(TAG, "mensaje fragmentado ignorado");
        return;
    }
    if (is_tune) {
        on_tune(ev);
        return;
    }
    if (is_fsm) {
        on_fsm_cmd(ev);
        return;
    }
    if (is_joy) {
        on_joy_cmd(ev);
        return;
    }
    motor_cmd_t cmd;
    if (!cmd_parse(ev->data, (size_t)ev->data_len, &cmd)) {
        ESP_LOGW(TAG, "payload invalido: '%.*s'", ev->data_len, ev->data);
        return;
    }
    // Pasa por el arbitro: solo se aplica en RC (la parada, siempre).
    fsm_task_motor(FSM_ORIGEN_MQTT, &cmd, false);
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
        esp_mqtt_client_subscribe(ev->client, TOPIC_MOTOR_TUNE, 0);
        esp_mqtt_client_subscribe(ev->client, TOPIC_FSM_CMD, 0);
        esp_mqtt_client_subscribe(ev->client, TOPIC_JOY_CMD, 0);
        ESP_LOGI(TAG, "conectado, sub a %s, %s, %s y %s", TOPIC_MOTOR_CMD,
                 TOPIC_MOTOR_TUNE, TOPIC_FSM_CMD, TOPIC_JOY_CMD);
        break;
    case MQTT_EVENT_DISCONNECTED:
        if (s_connected) {
            s_connected = false;
            // Frena solo si MQTT era el que manejaba: el joystick sigue.
            fsm_task_enlace_perdido(FSM_ORIGEN_MQTT);
            ESP_LOGW(TAG, "broker desconectado");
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
