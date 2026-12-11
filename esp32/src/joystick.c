// Plataforma "custom" de Bluepad32: los botones son ordenes para la maquina
// de estados y los sticks son comandos de motor que pasan por el arbitro
// (fsm_task_motor). Todos los callbacks corren en el loop de BTstack (la task
// de Bluetooth), asi que s_dev y s_joy no necesitan lock.
//
// Radio compartida con el WiFi: buscar joysticks (inquiry) la ocupa la mayor
// parte del tiempo y corta el WiFi. Por eso solo se busca durante la ventana
// de emparejamiento (JOY_PAREO_MS). El emparejamiento queda guardado en la
// NVS: el joystick se reconecta solo al apretar PS, y para eso alcanza con
// escuchar (page scan), que casi no usa la radio.

#include "joystick.h"
#include "joy_logic.h"
#include "fsm_task.h"
#include "config.h"

#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <btstack.h>
#include <btstack_port_esp32.h>
#include <btstack_run_loop.h>
#include <btstack_stdio_esp32.h>
#include <uni.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#ifndef CONFIG_BLUEPAD32_PLATFORM_CUSTOM
#error "Falta CONFIG_BLUEPAD32_PLATFORM_CUSTOM: borrar esp32/sdkconfig.esp32devkitc y recompilar"
#endif

static const char *TAG = "joystick";

static uni_hid_device_t *s_dev;          // el unico joystick aceptado
static joy_state_t       s_joy;
static fsm_estado_t      s_estado_luz;   // el estado que muestra la luz
static bool              s_luz_valida;
static btstack_timer_source_t s_pareo_timer;
static bool              s_pareo_abierto;

// BTstack listo para recibir pedidos de otras tasks (on_init_complete).
static volatile bool     s_bt_listo;

// Copia para otras tasks (los callbacks corren en la de BTstack).
static portMUX_TYPE      s_lock = portMUX_INITIALIZER_UNLOCKED;
static joystick_estado_t s_pub;

static void publicar(bool conectado, float stick_max)
{
    taskENTER_CRITICAL(&s_lock);
    s_pub = (joystick_estado_t){ conectado, stick_max };
    taskEXIT_CRITICAL(&s_lock);
}

void joystick_get(joystick_estado_t *out)
{
    taskENTER_CRITICAL(&s_lock);
    *out = s_pub;
    taskEXIT_CRITICAL(&s_lock);
}

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

// La luz muestra el estado de la FSM; vibra en cada cambio.
static void mostrar_estado(uni_hid_device_t *d)
{
    fsm_t f;
    fsm_task_get(&f);
    if (!d || (s_luz_valida && f.estado == s_estado_luz)) return;
    s_estado_luz = f.estado;
    s_luz_valida = true;

    uint8_t r = 0, g = 0, b = 0;
    switch (f.estado) {
    case FSM_INIT:  r = 0xff; g = 0xff; b = 0xff; break;   // blanco
    case FSM_IDLE:  b = 0xff; break;                       // azul
    case FSM_RC:    g = 0xff; break;                       // verde
    case FSM_AUTO:  r = 0x80; b = 0xff; break;             // violeta
    default:        r = 0xff; break;                       // ERROR, SAFE
    }
    if (d->report_parser.set_lightbar_color) {
        d->report_parser.set_lightbar_color(d, r, g, b);
    }
    if (d->report_parser.play_dual_rumble) {
        d->report_parser.play_dual_rumble(d, 0, 120, 128, 0);
    }
}

static void mandar_ordenes(uint16_t botones)
{
    fsm_ev_t ordenes[JOY_N_BOTONES];
    unsigned n = joy_ordenes(&s_joy, botones, ordenes);
    for (unsigned i = 0; i < n; i++) {
        if (!fsm_task_orden(ordenes[i], FSM_ORIGEN_JOYSTICK)) {
            ESP_LOGW(TAG, "cola de ordenes llena: %s descartada",
                     fsm_ev_name(ordenes[i]));
        }
    }
}

// Bluepad32 entrega los ejes en -512..511, con y positivo hacia abajo.
static float axis(int32_t v)
{
    return (float)v / 512.0f;
}

static void on_init(int argc, const char **argv)
{
    (void)argc; (void)argv;
    joy_init(&s_joy);
}

// ---- Ventana de emparejamiento (todo en la task de BTstack) ----

static void pareo_cerrar(void)
{
    btstack_run_loop_remove_timer(&s_pareo_timer);
    if (s_pareo_abierto) {
        s_pareo_abierto = false;
        uni_bt_stop_scanning_unsafe();
    }
}

static void pareo_vencido(btstack_timer_source_t *ts)
{
    (void)ts;
    pareo_cerrar();
    ESP_LOGI(TAG, "fin de la ventana de emparejamiento: un joystick ya "
                  "emparejado se conecta con PS");
}

static void pareo_abrir(void)
{
    if (s_dev) {
        ESP_LOGW(TAG, "ya hay un joystick conectado: no se busca otro");
        return;
    }
    btstack_run_loop_remove_timer(&s_pareo_timer);
    btstack_run_loop_set_timer_handler(&s_pareo_timer, pareo_vencido);
    btstack_run_loop_set_timer(&s_pareo_timer, JOY_PAREO_MS);
    btstack_run_loop_add_timer(&s_pareo_timer);
    if (!s_pareo_abierto) {
        s_pareo_abierto = true;
        uni_bt_start_scanning_and_autoconnect_unsafe();
    }
    ESP_LOGI(TAG, "emparejamiento abierto %d s: mantener PS + SHARE hasta que "
                  "parpadee", JOY_PAREO_MS / 1000);
}

static bool hay_joystick_guardado(void)
{
    btstack_link_key_iterator_t it;
    bd_addr_t addr;
    link_key_t key;
    link_key_type_t tipo;
    if (!gap_link_key_iterator_init(&it)) return false;
    bool hay = gap_link_key_iterator_get_next(&it, addr, key, &tipo);
    gap_link_key_iterator_done(&it);
    return hay;
}

static void on_init_complete(void)
{
    // Los emparejados entran aunque no se este buscando.
    uni_bt_allow_incoming_connections(true);
    if (hay_joystick_guardado()) {
        ESP_LOGI(TAG, "joystick emparejado guardado: apretar PS para conectar");
    } else {
        pareo_abrir();
    }
    s_bt_listo = true;
}

// ---- Pedidos desde otras tasks (MQTT): se ejecutan en la de BTstack ----

static void cb_parear(void *ctx)
{
    (void)ctx;
    pareo_abrir();
}

static void cb_olvidar(void *ctx)
{
    (void)ctx;
    uni_bt_del_keys_unsafe();
    ESP_LOGI(TAG, "joysticks emparejados borrados");
}

// Una registracion por pedido: si ya esta pendiente, BTstack no la agrega
// de nuevo (el pedido repetido se pierde, que da lo mismo).
static btstack_context_callback_registration_t s_req_parear  = { .callback = cb_parear };
static btstack_context_callback_registration_t s_req_olvidar = { .callback = cb_olvidar };

static bool pedir(btstack_context_callback_registration_t *req)
{
    if (!s_bt_listo) {
        ESP_LOGW(TAG, "Bluetooth apagado o arrancando (JOY_ENABLED %d)",
                 JOY_ENABLED);
        return false;
    }
    btstack_run_loop_execute_on_main_thread(req);
    return true;
}

bool joystick_parear(void)
{
    return pedir(&s_req_parear);
}

bool joystick_olvidar(void)
{
    return pedir(&s_req_olvidar);
}

static uni_error_t on_device_discovered(bd_addr_t addr, const char *name,
                                        uint16_t cod, uint8_t rssi)
{
    (void)addr; (void)name; (void)rssi;
    if (((cod & UNI_BT_COD_MINOR_MASK) & UNI_BT_COD_MINOR_KEYBOARD) ==
        UNI_BT_COD_MINOR_KEYBOARD) {
        return UNI_ERROR_IGNORE_DEVICE;
    }
    return UNI_ERROR_SUCCESS;
}

static void on_device_connected(uni_hid_device_t *d)
{
    ESP_LOGI(TAG, "conectado: %s", d->name);
}

static void on_device_disconnected(uni_hid_device_t *d)
{
    if (d != s_dev) return;
    s_dev = NULL;
    publicar(false, 0.0f);
    joy_init(&s_joy);
    fsm_task_enlace_perdido(FSM_ORIGEN_JOYSTICK);
    // El emparejamiento queda: no se vuelve a buscar.
    ESP_LOGW(TAG, "joystick desconectado: apretar PS para reconectar");
}

static uni_error_t on_device_ready(uni_hid_device_t *d)
{
    if (s_dev && s_dev != d) {
        ESP_LOGW(TAG, "ya hay un joystick: se rechaza %s", d->name);
        return UNI_ERROR_NO_SLOTS;
    }
    s_dev = d;
    pareo_cerrar();     // conectado: dejar de buscar libera la radio
    publicar(true, 0.0f);
    joy_init(&s_joy);
    s_luz_valida = false;
    mostrar_estado(d);
    ESP_LOGI(TAG, "listo: X = RC, O = IDLE, PS = ESTOP, triangulo = AUTO, "
                  "R1 = volver, OPTIONS = reset");
    return UNI_ERROR_SUCCESS;
}

static void on_controller_data(uni_hid_device_t *d, uni_controller_t *ctl)
{
#if JOY_DEBUG_LOG
    static uint32_t last_log;
    if (now_ms() - last_log >= 500) {
        last_log = now_ms();
        ESP_LOGI(TAG, "datos: aceptado=%d clase=%d x=%ld y=%ld rx=%ld ry=%ld "
                      "botones=0x%04x misc=0x%02x",
                 d == s_dev, (int)ctl->klass,
                 (long)ctl->gamepad.axis_x, (long)ctl->gamepad.axis_y,
                 (long)ctl->gamepad.axis_rx, (long)ctl->gamepad.axis_ry,
                 ctl->gamepad.buttons, ctl->gamepad.misc_buttons);
    }
#endif
    if (d != s_dev || ctl->klass != UNI_CONTROLLER_CLASS_GAMEPAD) return;
    const uni_gamepad_t *gp = &ctl->gamepad;

    // En el DS4: A = cruz, B = circulo, Y = triangulo, START = OPTIONS.
    uint16_t botones = 0;
    if (gp->buttons & BUTTON_A)                botones |= JOY_BTN_X;
    if (gp->buttons & BUTTON_B)                botones |= JOY_BTN_CIRCULO;
    if (gp->buttons & BUTTON_Y)                botones |= JOY_BTN_TRIANG;
    if (gp->buttons & BUTTON_SHOULDER_R)       botones |= JOY_BTN_R1;
    if (gp->misc_buttons & MISC_BUTTON_SYSTEM) botones |= JOY_BTN_PS;
    if (gp->misc_buttons & MISC_BUTTON_START)  botones |= JOY_BTN_OPTIONS;

    const joy_input_t in = {
        .lx = axis(gp->axis_x), .ly = -axis(gp->axis_y),
        .rx = axis(gp->axis_rx), .ry = -axis(gp->axis_ry),
        .botones = botones,
    };
    publicar(true, joy_stick_max(&in));
    mandar_ordenes(in.botones);

    motor_cmd_t cmd;
    if (joy_comando(&s_joy, &in, now_ms(), &cmd)) {
        bool aplicado = fsm_task_motor(FSM_ORIGEN_JOYSTICK, &cmd,
                                       joy_activo(&in));
#if JOY_DEBUG_LOG
        static uint32_t last_cmd_log;
        if (aplicado && now_ms() - last_cmd_log >= 500) {
            last_cmd_log = now_ms();
            ESP_LOGI(TAG, "comando: duty A=%.0f B=%.0f", cmd.value[0],
                     cmd.value[1]);
        }
#else
        (void)aplicado;
#endif
    }

    mostrar_estado(d);
}

static const uni_property_t *get_property(uni_property_idx_t idx)
{
    (void)idx;
    return NULL;
}

// Bluepad32 puede entregar el boton PS como evento aparte, sin pasarlo en
// misc_buttons.
static void on_oob_event(uni_platform_oob_event_t event, void *data)
{
    if (event != UNI_PLATFORM_OOB_GAMEPAD_SYSTEM_BUTTON || data != s_dev) {
        return;
    }
    if (!fsm_task_orden(FSM_EV_ORDEN_ESTOP, FSM_ORIGEN_JOYSTICK)) {
        ESP_LOGW(TAG, "cola de ordenes llena: ESTOP descartada");
    }
}

static struct uni_platform s_platform = {
    .name                   = "claus-qr",
    .init                   = on_init,
    .on_init_complete       = on_init_complete,
    .on_device_discovered   = on_device_discovered,
    .on_device_connected    = on_device_connected,
    .on_device_disconnected = on_device_disconnected,
    .on_device_ready        = on_device_ready,
    .on_oob_event           = on_oob_event,
    .on_controller_data     = on_controller_data,
    .get_property           = get_property,
};

// Como cuando corria en app_main: mismo stack, prioridad y nucleo (el del
// controlador Bluetooth). BTstack tiene que inicializarse en la misma task
// que corre su loop: guarda cual es para despertarla.
#define BT_TASK_PRIO     1
#define BT_TASK_CORE     0
#define BT_STACK_BYTES   8192

static void bt_task(void *arg)
{
    (void)arg;
#if defined(CONFIG_ESP_CONSOLE_UART) && !defined(CONFIG_BLUEPAD32_USB_CONSOLE_ENABLE)
    btstack_stdio_init();
#endif
    btstack_init();
    uni_platform_set_custom(&s_platform);
    uni_init(0, NULL);
    btstack_run_loop_execute();     // no vuelve
    vTaskDelete(NULL);
}

void joystick_start(void)
{
    if (xTaskCreatePinnedToCore(bt_task, "bt", BT_STACK_BYTES, NULL,
                                BT_TASK_PRIO, NULL, BT_TASK_CORE) != pdPASS) {
        abort();
    }
}
