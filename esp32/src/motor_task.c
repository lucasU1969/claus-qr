#include "motor_task.h"
#include "motor_driver.h"
#include "motor_calibration.h"
#include "config.h"

#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"

#define CONTROL_TASK_PRIO    10     // por encima de la task MQTT (5)
#define CONTROL_STACK_BYTES  3072

static const motor_curve_t CURVES[MOTOR_COUNT] = {
    { CURVE_A_POINTS, CURVE_LEN(CURVE_A_POINTS) },
    { CURVE_B_POINTS, CURVE_LEN(CURVE_B_POINTS) },
};

// s_lock protege s_channels y s_outputs.
static SemaphoreHandle_t s_lock;
static motor_channel_t   s_channels[MOTOR_COUNT];
static motor_output_t    s_outputs[MOTOR_COUNT];

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void control_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(CONTROL_PERIOD_MS));

        xSemaphoreTake(s_lock, portMAX_DELAY);
        uint32_t now = now_ms();
        for (int i = 0; i < MOTOR_COUNT; i++) {
            s_outputs[i] = motor_channel_step(&s_channels[i], now,
                                              CONTROL_PERIOD_MS);
            motor_driver_set(i, s_outputs[i].duty_pct);
        }
        xSemaphoreGive(s_lock);
    }
}

void motor_task_start(void)
{
    motor_driver_init();

    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) abort();
    for (int i = 0; i < MOTOR_COUNT; i++) {
        motor_channel_init(&s_channels[i], &CURVES[i]);
    }

    if (xTaskCreate(control_task, "motor_ctrl", CONTROL_STACK_BYTES, NULL,
                    CONTROL_TASK_PRIO, NULL) != pdPASS) {
        abort();
    }
}

void motor_task_apply(const motor_cmd_t *cmd)
{
    if (cmd->stop) {
        motor_task_stop_all();
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    uint32_t now = now_ms();
    for (int i = 0; i < MOTOR_COUNT; i++) {
        if (cmd->set[i]) {
            motor_channel_command(&s_channels[i], cmd->mode[i],
                                  cmd->value[i], now);
        }
    }
    xSemaphoreGive(s_lock);
}

void motor_task_stop_all(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < MOTOR_COUNT; i++) {
        motor_channel_stop(&s_channels[i]);
        s_outputs[i] = (motor_output_t){0};
        motor_driver_set(i, 0.0f);
    }
    xSemaphoreGive(s_lock);
}

void motor_task_get_status(motor_status_t out[MOTOR_COUNT])
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < MOTOR_COUNT; i++) {
        out[i] = (motor_status_t){
            .mode      = s_channels[i].mode,
            .target    = s_channels[i].target,
            .duty_pct  = s_outputs[i].duty_pct,
            .rpm_est   = s_outputs[i].rpm_est,
            .timed_out = s_channels[i].timed_out,
        };
    }
    xSemaphoreGive(s_lock);
}
