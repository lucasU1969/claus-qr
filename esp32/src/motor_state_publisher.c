#include "motor_state_publisher.h"
#include "mqtt_link.h"
#include "motor_task.h"
#include "config.h"

#include <stdio.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PUB_TASK_PRIO    3
#define PUB_STACK_BYTES  6144   // snprintf con floats y los logs de esp-mqtt

// Escribe el objeto JSON de un motor. Devuelve lo mismo que snprintf.
static int motor_json(char *dst, size_t size, const char *name,
                      const motor_status_t *m)
{
    // rpm medida: null si el encoder no da un dato valido.
    char rpm[16];
    if (m->enc.valid) snprintf(rpm, sizeof rpm, "%.1f", m->enc.rpm);
    else              snprintf(rpm, sizeof rpm, "null");

    return snprintf(dst, size,
        "\"%s\":{\"mode\":\"%s\",\"target\":%.1f,\"duty_pct\":%.1f,"
        "\"duty_ff\":%.1f,\"i\":%.2f,\"lazo\":\"%s\","
        "\"rpm_est\":%.1f,\"rpm\":%s,\"pos\":%ld,\"enc\":\"%s\","
        "\"iman\":\"%s\",\"trabado\":%s,\"timeout\":%s}",
        name,
        m->mode == MOTOR_MODE_DUTY ? "duty" : "rpm",
        m->target, m->duty_pct, m->duty_ff, m->pi_i,
        speed_loop_state_name(m->loop),
        m->rpm_est, rpm, (long)m->enc.position,
        encoder_state_name(m->enc.state), enc_magnet_name(m->enc.magnet),
        m->stalled ? "true" : "false",
        m->timed_out ? "true" : "false");
}

static void publish_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(STATE_PERIOD_MS));

        motor_status_t st[MOTOR_COUNT];
        motor_task_get_status(st);
        motor_tuning_t tu;
        motor_task_get_tuning(&tu);

        // static: no ocupan el stack (una sola task los usa). Con el broker
        // caido, esp-mqtt loguea desde esta task y con 4 KB se desbordaba.
        static char a[320], b[320], msg[900];
        int na = motor_json(a, sizeof a, "a", &st[0]);
        int nb = motor_json(b, sizeof b, "b", &st[1]);
        // Un motor que no entra dejaria el JSON cortado: mejor no mandarlo.
        if (na <= 0 || na >= (int)sizeof a || nb <= 0 || nb >= (int)sizeof b) {
            continue;
        }
        int n = snprintf(msg, sizeof msg,
            "{%s,%s,\"pi\":{\"kp\":%.4f,\"ki\":%.4f,\"i_max\":%.1f,"
            "\"tau_ref_ms\":%.0f,\"lazo_pedido\":%s,\"log\":%s},"
            "\"ts_ms\":%lu}",
            a, b, tu.pi.kp, tu.pi.ki, tu.pi.i_max, tu.pi.tau_ref_s * 1000.0f,
            tu.lazo_pedido ? "true" : "false", tu.log ? "true" : "false",
            (unsigned long)pdTICKS_TO_MS(xTaskGetTickCount()));
        if (n <= 0 || n >= (int)sizeof msg) continue;

        mqtt_link_publish(TOPIC_MOTOR_STATE, msg, n);
    }
}

void motor_state_publisher_start(void)
{
    if (xTaskCreate(publish_task, "motor_pub", PUB_STACK_BYTES, NULL,
                    PUB_TASK_PRIO, NULL) != pdPASS) {
        abort();
    }
}
