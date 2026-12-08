#include "encoders.h"
#include "as5600.h"
#include "i2c_buses.h"
#include "config.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#define DIAG_TASK_PRIO    1
#define DIAG_STACK_BYTES  4096   // printf con floats

static const char *TAG = "encoder";

typedef struct {
    char            name;
    bool            enabled;
    i2c_bus_id_t    bus;
    int             sign;
    as5600_t        chip;
    enc_est_t       est;
    encoder_state_t state;
    enc_magnet_t    magnet;
    uint8_t         agc;
    uint16_t        angle;
    uint32_t        errors;
    int64_t         last_try_us;      // ultimo intento estando caido
    int64_t         last_status_us;   // ultima lectura de STATUS
} channel_t;

static channel_t s_ch[ENCODER_COUNT] = {
    { .name = 'A', .enabled = ENC_A_ENABLED, .bus = I2C_BUS_0,
      .sign = ENC_A_SIGN },
    { .name = 'B', .enabled = ENC_B_ENABLED, .bus = I2C_BUS_1,
      .sign = ENC_B_SIGN },
};

// Lo que ven las otras tasks. Solo la task de control escribe.
static encoder_status_t s_pub[ENCODER_COUNT];
static portMUX_TYPE     s_lock = portMUX_INITIALIZER_UNLOCKED;

static void set_state(channel_t *c, encoder_state_t st)
{
    if (st == c->state) return;
    switch (st) {
    case ENC_ST_OK:
        ESP_LOGI(TAG, "%c: listo (iman %s, AGC %u)", c->name,
                 enc_magnet_name(c->magnet), c->agc);
        break;
    case ENC_ST_NO_RESPONSE:
        ESP_LOGW(TAG, "%c: sin respuesta en el bus %d (cableado, VCC, "
                 "pull-ups): reintentando cada %d ms", c->name, (int)c->bus,
                 ENC_RETRY_MS);
        break;
    case ENC_ST_NO_MAGNET:
        ESP_LOGW(TAG, "%c: no detecta el iman (centrado, a 0.5-3 mm)",
                 c->name);
        break;
    default:
        break;
    }
    c->state = st;
}

// Lectura fallida. Arrancando o ya caido, se lo da por caido enseguida; si
// venia andando, despues de ENC_FAIL_LIMIT seguidas.
static void on_fail(channel_t *c, int64_t now_us)
{
    c->errors++;
    if (c->state == ENC_ST_INIT || c->state == ENC_ST_NO_RESPONSE) {
        enc_est_resync(&c->est);
        c->last_try_us = now_us;
        set_state(c, ENC_ST_NO_RESPONSE);
        return;
    }
    enc_est_fail(&c->est);
    if (!c->est.sensor_ok) {
        c->last_try_us = now_us;
        set_state(c, ENC_ST_NO_RESPONSE);
    }
}

// Devuelve si se puede leer el angulo (hay iman).
static bool check_magnet(channel_t *c, int64_t now_us)
{
    uint8_t status, agc;
    if (as5600_read_status(&c->chip, &status, &agc) != ESP_OK) {
        on_fail(c, now_us);
        return false;
    }
    c->last_status_us = now_us;
    c->agc = agc;
    enc_magnet_t m = enc_magnet_from_status(status);
    if (m != c->magnet && c->state == ENC_ST_OK) {
        ESP_LOGW(TAG, "%c: iman %s (AGC %u)", c->name, enc_magnet_name(m),
                 agc);
    }
    c->magnet = m;
    if (m == ENC_MAGNET_NONE) {
        enc_est_resync(&c->est);
        set_state(c, ENC_ST_NO_MAGNET);
        return false;
    }
    return true;
}

static void sample_one(channel_t *c, int64_t now_us)
{
    if (c->state == ENC_ST_NO_RESPONSE &&
        now_us - c->last_try_us < (int64_t)ENC_RETRY_MS * 1000) {
        return;
    }

    bool status_due = c->state != ENC_ST_OK ||
        now_us - c->last_status_us >= (int64_t)ENC_STATUS_PERIOD_MS * 1000;
    if (status_due && !check_magnet(c, now_us)) return;

    uint16_t angle;
    if (as5600_read_raw(&c->chip, &angle) != ESP_OK) {
        on_fail(c, now_us);
        return;
    }
    // Tiempo al terminar la lectura: excluye la espera por el bus (la IMU
    // puede tenerlo tomado), que no es parte de la muestra.
    uint32_t t_us = (uint32_t)esp_timer_get_time();
    c->angle = angle;
    enc_est_sample(&c->est, angle, t_us);
    set_state(c, ENC_ST_OK);
}

static void publish(int i)
{
    const channel_t *c = &s_ch[i];
    encoder_status_t st = {
        .state    = c->state,
        .valid    = c->state == ENC_ST_OK && c->est.valid,
        .rpm      = c->est.rpm,
        .rpm_raw  = c->est.rpm_raw,
        .position = c->est.position,
        .angle    = c->angle,
        .magnet   = c->magnet,
        .agc      = c->agc,
        .errors   = c->errors,
    };
    if (!st.valid) st.rpm = st.rpm_raw = 0.0f;
    taskENTER_CRITICAL(&s_lock);
    s_pub[i] = st;
    taskEXIT_CRITICAL(&s_lock);
}

void encoders_sample(void)
{
    for (int i = 0; i < ENCODER_COUNT; i++) {
        channel_t *c = &s_ch[i];
        if (!c->enabled) continue;
        sample_one(c, esp_timer_get_time());
        publish(i);
    }
}

void encoders_get(int i, encoder_status_t *out)
{
    if (i < 0 || i >= ENCODER_COUNT) {
        *out = (encoder_status_t){ .state = ENC_ST_DISABLED };
        return;
    }
    taskENTER_CRITICAL(&s_lock);
    *out = s_pub[i];
    taskEXIT_CRITICAL(&s_lock);
}

const char *encoder_state_name(encoder_state_t s)
{
    switch (s) {
    case ENC_ST_DISABLED:    return "deshabilitado";
    case ENC_ST_INIT:        return "iniciando";
    case ENC_ST_OK:          return "ok";
    case ENC_ST_NO_RESPONSE: return "sin_respuesta";
    case ENC_ST_NO_MAGNET:   return "sin_iman";
    default:                 return "?";
    }
}

static void diag_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(ENC_DIAG_LOG_MS));
        for (int i = 0; i < ENCODER_COUNT; i++) {
            if (!s_ch[i].enabled) continue;
            encoder_status_t st;
            encoders_get(i, &st);
            if (st.state == ENC_ST_OK) {
                ESP_LOGI(TAG, "%c: ang %4u (%5.1f gr) rpm %6.1f pos %ld "
                         "iman %s AGC %u err %lu", s_ch[i].name, st.angle,
                         st.angle * 360.0f / ENC_COUNTS_PER_REV, st.rpm,
                         (long)st.position, enc_magnet_name(st.magnet),
                         st.agc, (unsigned long)st.errors);
            } else {
                ESP_LOGI(TAG, "%c: %s err %lu", s_ch[i].name,
                         encoder_state_name(st.state),
                         (unsigned long)st.errors);
            }
        }
    }
}

void encoders_init(void)
{
    for (int i = 0; i < ENCODER_COUNT; i++) {
        channel_t *c = &s_ch[i];
        c->state = c->enabled ? ENC_ST_INIT : ENC_ST_DISABLED;
        enc_est_init(&c->est, c->sign, ENC_WINDOW_SAMPLES, ENC_FILTER_TAU_MS,
                     ENC_FAIL_LIMIT);
        if (c->enabled) {
            esp_err_t err = as5600_init(&c->chip, i2c_bus_get(c->bus));
            if (err != ESP_OK) {
                // Sin dispositivo, cada lectura falla y queda sin_respuesta.
                ESP_LOGE(TAG, "%c: no se pudo agregar al bus %d: %s",
                         c->name, (int)c->bus, esp_err_to_name(err));
            }
        }
        publish(i);
    }

    if (ENC_DIAG_LOG_MS > 0 && (ENC_A_ENABLED || ENC_B_ENABLED)) {
        if (xTaskCreate(diag_task, "enc_diag", DIAG_STACK_BYTES, NULL,
                        DIAG_TASK_PRIO, NULL) != pdPASS) {
            ESP_LOGE(TAG, "no se pudo crear la task de diagnostico");
        }
    }
}
