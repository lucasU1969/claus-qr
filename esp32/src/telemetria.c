#include "telemetria.h"
#include "estado_barco.h"
#include "mqtt_link.h"
#include "config.h"

#include <stdarg.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#define TELEM_TASK_PRIO    3
#define TELEM_STACK_BYTES  4096
#define TELEM_MSG_BYTES    1024

static const char *TAG = "telemetria";

// Buffer de salida: cada add() escribe a continuacion. Si no entra, queda
// marcado y el mensaje no se manda.
typedef struct {
    char *buf;
    int   size, len;
    bool  overflow;
} out_t;

static void add(out_t *o, const char *fmt, ...)
{
    if (o->overflow) return;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(o->buf + o->len, o->size - o->len, fmt, ap);
    va_end(ap);
    if (n < 0 || n >= o->size - o->len) {
        o->overflow = true;
        return;
    }
    o->len += n;
}

// Edad en ms, o -1 si el dato no existe.
static long edad_or_none(bool valid, uint32_t edad_ms)
{
    return valid ? (long)edad_ms : -1L;
}

static int build_json(const estado_barco_t *e, uint32_t seq, char *buf,
                      int size)
{
    out_t o = { .buf = buf, .size = size };

    add(&o, "{\"seq\":%lu,\"ts_ms\":%lu", (unsigned long)seq,
        (unsigned long)e->ts_ms);

    add(&o, ",\"motor\":{");
    for (int i = 0; i < MOTOR_COUNT; i++) {
        const motor_status_t *m = &e->motor[i];
        add(&o, "%s\"%c\":{\"mode\":\"%s\",\"target\":%.1f,"
                "\"rpm_ref\":%.1f,\"rm\":%.1f,\"duty\":%.1f,",
            i ? "," : "", 'a' + i,
            m->mode == MOTOR_MODE_DUTY ? "duty" : "rpm", m->target,
            m->rpm_ref, m->rpm_model, m->duty_pct);
        if (m->enc.valid) add(&o, "\"rpm\":%.1f,", m->enc.rpm);
        else              add(&o, "\"rpm\":null,");
        add(&o, "\"lazo\":\"%s\",\"enc\":\"%s\",\"trabado\":%s,"
                "\"timeout\":%s}",
            speed_loop_state_name(m->loop), encoder_state_name(m->enc.state),
            m->stalled ? "true" : "false", m->timed_out ? "true" : "false");
    }
    add(&o, "}");

    add(&o, ",\"sonar\":[");
    bool first = true;
    for (int i = 0; i < ESTADO_SONARES; i++) {
        const estado_sonar_t *s = &e->sonar[i];
        if (!s->enabled) continue;
        add(&o, "%s{\"id\":%d,\"estado\":\"%s\",\"mm\":%lu,\"edad_ms\":%ld}",
            first ? "" : ",", i + 1,
            s->valid ? sonar_status_name(s->r.result.status) : "sin_datos",
            s->valid ? (unsigned long)s->r.result.mm : 0UL,
            edad_or_none(s->valid, s->edad_ms));
        first = false;
    }
    add(&o, "]");

    add(&o, ",\"bat\":{\"v\":%.2f,\"pct\":%d,\"nivel\":\"%s\",\"edad_ms\":%ld}",
        e->bat.pack_v, e->bat.percent,
        e->bat.valid ? bat_level_name(e->bat.level) : "sin_datos",
        edad_or_none(e->bat.valid, e->bat_edad_ms));

    add(&o, ",\"imu\":{\"rumbo\":%.1f,\"giro_dps\":%.1f,\"roll\":%.1f,"
            "\"pitch\":%.1f,\"estado\":\"%s\",\"edad_ms\":%ld}}",
        e->imu.heading_deg, e->imu.yaw_rate_dps, e->imu.roll_deg,
        e->imu.pitch_deg, imu_state_name(e->imu.state),
        edad_or_none(e->imu_valid, e->imu_edad_ms));

    return o.overflow ? -1 : o.len;
}

static void telem_task(void *arg)
{
    (void)arg;
    static char msg[TELEM_MSG_BYTES];   // static: no ocupa el stack
    uint32_t seq = 0;
    bool warned = false;

    TickType_t last = xTaskGetTickCount();
    while (1) {
        // Periodo fijo: vTaskDelayUntil no acumula lo que tarda cada vuelta.
        vTaskDelayUntil(&last, pdMS_TO_TICKS(TELEM_PERIOD_MS));

        estado_barco_t e;
        estado_barco_get(&e);
        seq++;

        int n = build_json(&e, seq, msg, sizeof msg);
        if (n < 0) {
            if (!warned) ESP_LOGE(TAG, "el mensaje no entra en %d bytes",
                                  TELEM_MSG_BYTES);
            warned = true;
            continue;
        }
        mqtt_link_publish(TOPIC_TELEMETRIA, msg, n);
    }
}

void telemetria_start(void)
{
    if (xTaskCreate(telem_task, "telem", TELEM_STACK_BYTES, NULL,
                    TELEM_TASK_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "no se pudo crear la task");
    }
}
