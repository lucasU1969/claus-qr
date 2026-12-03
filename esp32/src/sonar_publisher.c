#include "sonar_publisher.h"
#include "sonar_task.h"
#include "mqtt_link.h"

#include <stdio.h>
#include <stdlib.h>
#include "freertos/task.h"
#include "esp_log.h"

#define PUB_TASK_PRIO    3
#define PUB_STACK_BYTES  4096
#define QUEUE_LEN        8
#define LOG_EVERY        8     // 1 de cada N mediciones de cada sensor

static const char *TAG = "sonar";
static QueueHandle_t s_queue;

static void publish_task(void *arg)
{
    (void)arg;
    sonar_reading_t r;
    while (1) {
        xQueueReceive(s_queue, &r, portMAX_DELAY);
        const char *status = sonar_status_name(r.result.status);

        if (r.seq % LOG_EVERY == 1) {
            ESP_LOGI(TAG, "s%d %-14s %lu mm (%lu us)", r.id, status,
                     (unsigned long)r.result.mm,
                     (unsigned long)r.result.echo_us);
        }

        char msg[128];
        int n = snprintf(msg, sizeof msg,
            "{\"id\":%d,\"status\":\"%s\",\"mm\":%lu,\"echo_us\":%lu,"
            "\"seq\":%lu,\"ts_ms\":%lu}",
            r.id, status, (unsigned long)r.result.mm,
            (unsigned long)r.result.echo_us, (unsigned long)r.seq,
            (unsigned long)r.ts_ms);
        if (n <= 0 || n >= (int)sizeof msg) continue;

        esp_mqtt_client_handle_t client = mqtt_link_get_client();
        if (client) {
            esp_mqtt_client_publish(client, TOPIC_SONAR_STATE, msg, n, 0, 0);
        }
    }
}

void sonar_publisher_start(void)
{
    s_queue = xQueueCreate(QUEUE_LEN, sizeof(sonar_reading_t));
    if (!s_queue ||
        xTaskCreate(publish_task, "sonar_pub", PUB_STACK_BYTES, NULL,
                    PUB_TASK_PRIO, NULL) != pdPASS) {
        abort();
    }
    sonar_task_start(s_queue);
}
