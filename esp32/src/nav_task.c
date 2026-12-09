#include "nav_task.h"
#include "nav_logic.h"
#include "fsm_task.h"
#include "imu_monitor.h"
#include "motor_task.h"
#include "sonar_task.h"
#include "mqtt_link.h"
#include "config.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#define NAV_TASK_PRIO    6        // debajo de la FSM (7), arriba de la IMU (5)
#define NAV_STACK_BYTES  6144     // snprintf con floats

#define GRAD_A_RAD  ((float)M_PI / 180.0f)

static const char *TAG = "nav";

// El navegador ocupa ~10 KB (el filtro tiene un arreglo por punto del
// mapa): va en el heap, reservado una vez al arrancar. Estatico no entra en
// la DRAM junto con el Bluetooth.
static nav_t     *s_nav;
static nav_ctrl_t s_ctrl;

// Lo que hace falta entre ticks para armar la entrada del navegador.
typedef struct {
    int64_t  t0_us;              // al entrar a AUTO
    float    t_prev;
    float    rumbo_prev_deg;     // heading_deg del tick anterior (0..360)
    float    giro_deg;           // rumbo acumulado, horario (como la IMU)
    float    odo_m;
    uint32_t seq_izq, seq_frente;
    float    dl, df;
    bool     falla_avisada;
    uint32_t pub_ms;
} nav_estado_t;

static nav_estado_t s;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void entrar_auto(const imu_status_t *imu)
{
    nav_init(s_nav);
    nav_ctrl_init(&s_ctrl);
    s = (nav_estado_t){
        .t0_us = esp_timer_get_time(),
        .rumbo_prev_deg = imu->heading_deg,
        .dl = INFINITY, .df = INFINITY,
    };
    // Las mediciones que ya estaban no son nuevas.
    sonar_reading_t r;
    if (sonar_task_last(FSM_SONAR_IZQ, &r)) s.seq_izq = r.seq;
    if (sonar_task_last(FSM_SONAR_FRENTE, &r)) s.seq_frente = r.seq;
    ESP_LOGI(TAG, "arranca el navegador");
}

// Ultima medicion del sonar `id` en metros (INFINITY sin eco). Devuelve si
// es nueva desde la ultima vez.
static bool leer_sonar(int id, uint32_t *seq, float *d)
{
    sonar_reading_t r;
    if (!sonar_task_last(id, &r) || r.seq == *seq) return false;
    *seq = r.seq;
    *d = r.result.status == SONAR_OK ? r.result.mm / 1000.0f : INFINITY;
    return true;
}

// RPM de un motor: la del encoder si sirve; si no, la estimada con la curva.
static float rpm_motor(const motor_status_t *m)
{
    return m->enc.valid ? m->enc.rpm : m->rpm_est;
}

static int fmt_dist(char *b, size_t n, float d)
{
    return isfinite(d) ? snprintf(b, n, "%.2f", d) : snprintf(b, n, "null");
}

static void publicar(const nav_salida_t *o, float psi)
{
    if (!mqtt_link_connected()) return;
    float s_m, conf;
    nav_loc_estimacion(&s_nav->loc, &s_m, &conf);
    char dl[12], df[12], msg[320];
    fmt_dist(dl, sizeof dl, s.dl);
    fmt_dist(df, sizeof df, s.df);
    int len = snprintf(msg, sizeof msg,
        "{\"fase\":\"%s\",\"vueltas\":%u,\"giro_vuelta_deg\":%.0f,"
        "\"s_m\":%.1f,\"conf\":%.2f,\"ajuste\":%.2f,\"odo_m\":%.1f,"
        "\"v\":%.2f,\"w\":%.2f,\"dl\":%s,\"df\":%s,\"falla\":\"%s\","
        "\"descartes\":%u,\"cruces\":%u,\"t_s\":%.1f}",
        nav_fase_name(s_nav->fase), nav_vueltas(s_nav),
        nav_giro_vuelta(s_nav, psi) / GRAD_A_RAD, s_m, conf,
        s_nav->loc.ajuste, s.odo_m, o->v, o->w, dl, df,
        nav_falla_name(s_nav->falla), s_nav->descartes, s_nav->cruces, s.t_prev);
    if (len > 0 && len < (int)sizeof msg) {
        mqtt_link_publish(TOPIC_NAV_ESTADO, msg, len);
    }
}

static void paso(const imu_status_t *imu)
{
    const float t = (float)((esp_timer_get_time() - s.t0_us) / 1000) / 1000.0f;
    const float dt = t - s.t_prev;
    s.t_prev = t;

    // Rumbo acumulado: la IMU da 0..360 creciendo a estribor; el navegador
    // usa radianes sin envolver, creciendo a babor.
    float d = imu->heading_deg - s.rumbo_prev_deg;
    if (d > 180.0f) d -= 360.0f;
    if (d < -180.0f) d += 360.0f;
    s.rumbo_prev_deg = imu->heading_deg;
    s.giro_deg += d;
    const float psi = -s.giro_deg * GRAD_A_RAD;
    const float w_med = -imu->yaw_rate_dps * GRAD_A_RAD;

    // Odometria: lo que avanzan los dos motores en promedio. Solo hacia
    // adelante: el navegador mide el recorrido a lo largo de lo que sigue.
    motor_status_t m[MOTOR_COUNT];
    motor_task_get_status(m);
    const float v = (rpm_motor(&m[0]) + rpm_motor(&m[1])) / 2 / NAV_RPM_POR_MPS;
    if (v > 0 && dt > 0) s.odo_m += v * dt;

    nav_entrada_t in = {
        .t_s = t, .psi = psi, .odo_m = s.odo_m,
        .dl_nueva = leer_sonar(FSM_SONAR_IZQ, &s.seq_izq, &s.dl),
        .df_nueva = leer_sonar(FSM_SONAR_FRENTE, &s.seq_frente, &s.df),
    };
    in.dl_m = s.dl;
    in.df_m = s.df;
    const nav_fase_t fase_antes = s_nav->fase;
    const nav_salida_t o = nav_paso(s_nav, &in);
    if (s_nav->fase != fase_antes) {
        ESP_LOGI(TAG, "%s -> %s (vueltas %u)", nav_fase_name(fase_antes),
                 nav_fase_name(s_nav->fase), nav_vueltas(s_nav));
    }

    // A los motores, siempre por la FSM: fuera de AUTO lo descarta.
    float rpm_a, rpm_b;
    nav_ctrl_rpm(&s_ctrl, &o, w_med, dt, &rpm_a, &rpm_b);
    motor_cmd_t cmd = {
        .set = { true, true },
        .mode = { MOTOR_MODE_RPM, MOTOR_MODE_RPM },
        .value = { rpm_a, rpm_b },     // A = izquierdo, B = derecho
    };
    fsm_task_motor(FSM_ORIGEN_NAVEGADOR, &cmd, false);

    if (s_nav->falla != NAV_FALLA_NINGUNA && !s.falla_avisada) {
        // Si la cola esta llena se reintenta en el proximo tick.
        s.falla_avisada = fsm_task_orden(FSM_EV_AUTO_FALLA, FSM_ORIGEN_NAVEGADOR);
        if (s.falla_avisada) {
            ESP_LOGW(TAG, "falla: %s", nav_falla_name(s_nav->falla));
        }
    }

    const uint32_t ahora = now_ms();
    if (ahora - s.pub_ms >= NAV_PUBLICAR_MS) {
        s.pub_ms = ahora;
        publicar(&o, psi);
    }
}

static void nav_task(void *arg)
{
    (void)arg;
    bool en_auto = false;
    TickType_t ultimo = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(NAV_PERIOD_MS));
        fsm_t f;
        fsm_task_get(&f);
        if (f.estado != FSM_AUTO) {
            if (en_auto) {
                ESP_LOGI(TAG, "fin de AUTO: %u vueltas", nav_vueltas(s_nav));
            }
            en_auto = false;
            continue;
        }
        imu_status_t imu;
        imu_monitor_get(&imu);
        if (!en_auto) {
            en_auto = true;
            entrar_auto(&imu);
        }
        paso(&imu);
    }
}

void nav_task_start(void)
{
    s_nav = malloc(sizeof *s_nav);
    if (!s_nav) abort();
    nav_init(s_nav);
    ESP_LOGI(TAG, "navegador: %u bytes", (unsigned)sizeof *s_nav);
    if (xTaskCreate(nav_task, "nav", NAV_STACK_BYTES, NULL, NAV_TASK_PRIO,
                    NULL) != pdPASS) {
        abort();
    }
}
