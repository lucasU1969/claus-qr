#include "motor_state_publisher.h"
#include "mqtt_link.h"
#include "motor_task.h"
#include "config.h"

#include <stdio.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PUB_TASK_PRIO    3
#define PUB_STACK_BYTES  4096

// Escribe el objeto JSON de un motor. Devuelve lo mismo que snprintf.
static int motor_json(char *dst, size_t size, const char *name,
                      const motor_status_t *m)
{
    return snprintf(dst, size,
        "\"%s\":{\"mode\":\"%s\",\"target\":%.1f,\"duty_pct\":%.1f,"
        "\"rpm_est\":%.1f,\"timeout\":%s}",
        name,
        m->mode == MOTOR_MODE_DUTY ? "duty" : "rpm",
        m->target, m->duty_pct, m->rpm_est,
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

        char a[128], b[128], msg[300];
        motor_json(a, sizeof a, "a", &st[0]);
        motor_json(b, sizeof b, "b", &st[1]);
        int n = snprintf(msg, sizeof msg, "{%s,%s,\"ts_ms\":%lu}", a, b,
                         (unsigned long)pdTICKS_TO_MS(xTaskGetTickCount()));
        if (n <= 0 || n >= (int)sizeof msg) continue;

        // QoS 0: si no hay conexion el mensaje simplemente se descarta.
        esp_mqtt_client_publish(mqtt_link_get_client(), TOPIC_MOTOR_STATE,
                                msg, n, 0, 0);
    }
}

void motor_state_publisher_start(void)
{
    if (xTaskCreate(publish_task, "motor_pub", PUB_STACK_BYTES, NULL,
                    PUB_TASK_PRIO, NULL) != pdPASS) {
        abort();
    }
}
