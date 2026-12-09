// Plataforma "custom" de Bluepad32: recibe los reportes del joystick y los
// pasa a motor_task. Todos los callbacks corren en el loop de BTstack (la task
// de app_main), asi que s_dev y s_joy no necesitan lock.

#include "joystick.h"
#include "joy_logic.h"
#include "motor_task.h"
#include "config.h"

#include <math.h>

#include "freertos/FreeRTOS.h"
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

static uni_hid_device_t *s_dev;   // el unico joystick aceptado
static joy_state_t       s_joy;
static bool              s_prev_arm;   // X en el reporte anterior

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

// Rojo = desarmado, verde = armado.
static void show_state(uni_hid_device_t *d)
{
    if (d && d->report_parser.set_lightbar_color) {
        if (s_joy.armed) {
            d->report_parser.set_lightbar_color(d, 0x00, 0xff, 0x00);
        } else {
            d->report_parser.set_lightbar_color(d, 0xff, 0x00, 0x00);
        }
    }
    if (d && d->report_parser.play_dual_rumble) {
        d->report_parser.play_dual_rumble(d, 0, 120, 128, 0);
    }
}

static void run_action(joy_action_t act, const motor_cmd_t *cmd)
{
    if (act == JOY_APPLY) {
        motor_task_apply(cmd);
    } else if (act == JOY_STOP) {
        motor_task_stop_all();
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

static void on_init_complete(void)
{
    uni_bt_del_keys_unsafe();
    uni_bt_start_scanning_and_autoconnect_unsafe();
    uni_bt_allow_incoming_connections(true);
    ESP_LOGI(TAG, "buscando joystick: mantener PS + SHARE hasta que parpadee");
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
    run_action(joy_disconnect(&s_joy), NULL);
    uni_bt_del_keys_unsafe();
    ESP_LOGW(TAG, "joystick desconectado -> motores detenidos");
}

static uni_error_t on_device_ready(uni_hid_device_t *d)
{
    if (s_dev && s_dev != d) {
        ESP_LOGW(TAG, "ya hay un joystick: se rechaza %s", d->name);
        return UNI_ERROR_NO_SLOTS;
    }
    s_dev = d;
    publicar(true, 0.0f);
    joy_init(&s_joy);
    show_state(d);
    ESP_LOGI(TAG, "listo (desarmado): X arma, O o PS frenan");
    return UNI_ERROR_SUCCESS;
}

static void on_controller_data(uni_hid_device_t *d, uni_controller_t *ctl)
{
#if JOY_DEBUG_LOG
    static uint32_t last_log;
    if (now_ms() - last_log >= 500) {
        last_log = now_ms();
        ESP_LOGI(TAG, "datos: aceptado=%d clase=%d x=%ld y=%ld rx=%ld ry=%ld "
                      "botones=0x%04x misc=0x%02x armado=%d",
                 d == s_dev, (int)ctl->klass,
                 (long)ctl->gamepad.axis_x, (long)ctl->gamepad.axis_y,
                 (long)ctl->gamepad.axis_rx, (long)ctl->gamepad.axis_ry,
                 ctl->gamepad.buttons, ctl->gamepad.misc_buttons,
                 s_joy.armed);
    }
#endif
    if (d != s_dev || ctl->klass != UNI_CONTROLLER_CLASS_GAMEPAD) return;
    const uni_gamepad_t *gp = &ctl->gamepad;

    // En el DS4: A = cruz, B = circulo.
    const joy_input_t in = {
        .lx     =  axis(gp->axis_x),
        .ly     = -axis(gp->axis_y),
        .rx     =  axis(gp->axis_rx),
        .ry     = -axis(gp->axis_ry),
        .arm    = (gp->buttons & BUTTON_A) != 0,
        .disarm = (gp->buttons & BUTTON_B) != 0 ||
                  (gp->misc_buttons & MISC_BUTTON_SYSTEM) != 0,
    };
    publicar(true, fmaxf(fmaxf(fabsf(in.lx), fabsf(in.ly)),
                         fmaxf(fabsf(in.rx), fabsf(in.ry))));

    bool was_armed = s_joy.armed;
    motor_cmd_t cmd;
    joy_action_t act = joy_update(&s_joy, &in, now_ms(), &cmd);
#if JOY_DEBUG_LOG
    static uint32_t last_cmd_log;
    if (act == JOY_APPLY && now_ms() - last_cmd_log >= 500) {
        last_cmd_log = now_ms();
        ESP_LOGI(TAG, "comando: duty A=%.0f B=%.0f", cmd.value[0], cmd.value[1]);
    }
#endif
    run_action(act, &cmd);

    if (s_joy.armed != was_armed) {
        ESP_LOGI(TAG, "%s", s_joy.armed ? "ARMADO" : "desarmado -> motores detenidos");
        show_state(d);
    } else if (!s_joy.armed && in.arm && !s_prev_arm) {
        ESP_LOGW(TAG, "para armar, soltar los sticks (centrados)");
    }
    s_prev_arm = in.arm;
}

static const uni_property_t *get_property(uni_property_idx_t idx)
{
    (void)idx;
    return NULL;
}

static void on_oob_event(uni_platform_oob_event_t event, void *data)
{
    if (event != UNI_PLATFORM_OOB_GAMEPAD_SYSTEM_BUTTON || data != s_dev) {
        return;
    }
    bool was_armed = s_joy.armed;
    run_action(joy_disconnect(&s_joy), NULL);
    if (was_armed) {
        ESP_LOGI(TAG, "PS -> desarmado, motores detenidos");
        show_state(s_dev);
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

void joystick_run(void)
{
#if defined(CONFIG_ESP_CONSOLE_UART) && !defined(CONFIG_BLUEPAD32_USB_CONSOLE_ENABLE)
    btstack_stdio_init();
#endif
    btstack_init();
    uni_platform_set_custom(&s_platform);
    uni_init(0, NULL);
    btstack_run_loop_execute();
}
