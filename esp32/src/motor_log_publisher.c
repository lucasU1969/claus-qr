// Las muestras van por lotes (unas 5 por mensaje, cada LOG_PERIOD_MS): a
// 100 Hz, un mensaje por muestra seria demasiado para el WiFi, y cada muestra
// lleva su tiempo del ESP32, asi que el jitter de llegada no importa.
//
//   {"seq":1234,"s":[[t_ms, <motor a>, <motor b>], ...]}
//   <motor> = target, rpm_ref, rm, rpm, duty, ff, i, lazo
//
// seq es el de la primera muestra; las demas son consecutivas. rpm es null si
// el encoder no dio un dato valido; lazo es 0 abierto, 1 cerrado, 2
// abierto_falla. Formato en COMMS.md.
#include "motor_log_publisher.h"
#include "motor_task.h"
#include "mqtt_link.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LOG_TASK_PRIO    3
#define LOG_STACK_BYTES  4096
#define LOG_PERIOD_MS    50
#define LOG_PER_MSG      6      // ~120 bytes por muestra: el mensaje < 800

static char s_msg[LOG_PER_MSG * 160 + 64];

static int add(char *dst, size_t size, int at, const char *fmt, ...)
    __attribute__((format(printf, 4, 5)));

static int add(char *dst, size_t size, int at, const char *fmt, ...)
{
    if (at < 0 || (size_t)at >= size) return -1;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(dst + at, size - (size_t)at, fmt, ap);
    va_end(ap);
    if (n < 0 || (size_t)(at + n) >= size) return -1;
    return at + n;
}

static int format_batch(const motor_log_sample_t *s, int n)
{
    int at = add(s_msg, sizeof s_msg, 0, "{\"seq\":%lu,\"s\":[",
                 (unsigned long)s[0].seq);
    for (int k = 0; k < n; k++) {
        at = add(s_msg, sizeof s_msg, at, "%s[%lu", k ? "," : "",
                 (unsigned long)s[k].t_ms);
        for (int i = 0; i < MOTOR_COUNT; i++) {
            const motor_log_motor_t *m = &s[k].m[i];
            char rpm[16];
            if (isfinite(m->rpm)) snprintf(rpm, sizeof rpm, "%.1f", m->rpm);
            else                  snprintf(rpm, sizeof rpm, "null");
            at = add(s_msg, sizeof s_msg, at,
                     ",%.1f,%.1f,%.1f,%s,%.1f,%.1f,%.2f,%u",
                     m->target, m->rpm_ref, m->rm, rpm, m->duty, m->ff, m->i,
                     (unsigned)m->loop);
        }
        at = add(s_msg, sizeof s_msg, at, "]");
    }
    return add(s_msg, sizeof s_msg, at, "]}");
}

static void log_task(void *arg)
{
    (void)arg;
    motor_log_sample_t batch[LOG_PER_MSG];
    TickType_t last = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(LOG_PERIOD_MS));
        // Vaciar lo acumulado (despues de una pausa del WiFi puede haber
        // mas de un lote).
        int n;
        while ((n = motor_task_log_read(batch, LOG_PER_MSG)) > 0) {
            int len = format_batch(batch, n);
            if (len > 0) mqtt_link_publish(TOPIC_MOTOR_LOG, s_msg, len);
        }
    }
}

void motor_log_publisher_start(void)
{
    if (xTaskCreate(log_task, "motor_log", LOG_STACK_BYTES, NULL,
                    LOG_TASK_PRIO, NULL) != pdPASS) {
        abort();
    }
}
