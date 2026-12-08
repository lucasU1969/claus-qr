#include "motor_task.h"
#include "motor_driver.h"
#include "motor_calibration.h"
#include "encoders.h"
#include "enc_logic.h"
#include "config.h"

#include <math.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"

#define CONTROL_TASK_PRIO    10     // por encima de la task MQTT (5)
#define CONTROL_STACK_BYTES  4096   // I2C de los encoders y sus logs

static const motor_curve_t CURVES[MOTOR_COUNT] = {
    { CURVE_A_POINTS, CURVE_LEN(CURVE_A_POINTS) },
    { CURVE_B_POINTS, CURVE_LEN(CURVE_B_POINTS) },
};

// s_lock protege s_channels y s_outputs.
static SemaphoreHandle_t s_lock;
static motor_channel_t   s_channels[MOTOR_COUNT];
static motor_output_t    s_outputs[MOTOR_COUNT];
static enc_stall_t       s_stall[MOTOR_COUNT];

_Static_assert(ENCODER_COUNT == MOTOR_COUNT, "un encoder por motor");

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

        // Fuera del lock: la lectura I2C puede esperar a que la IMU suelte
        // el bus 0, y no tiene que trabar a quien manda comandos.
        encoders_sample();

        xSemaphoreTake(s_lock, portMAX_DELAY);
        uint32_t now = now_ms();
        for (int i = 0; i < MOTOR_COUNT; i++) {
            s_outputs[i] = motor_channel_step(&s_channels[i], now,
                                              CONTROL_PERIOD_MS);
            motor_driver_set(i, s_outputs[i].duty_pct);

            // Lazo abierto todavia: la medicion solo se informa.
            encoder_status_t enc;
            encoders_get(i, &enc);
            enc_stall_update(&s_stall[i], fabsf(s_outputs[i].duty_pct),
                             fabsf(enc.rpm), enc.valid, now);
        }
        xSemaphoreGive(s_lock);
    }
}

void motor_task_start(void)
{
    motor_driver_init();
    encoders_init();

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
            .stalled   = s_stall[i].stalled,
        };
        encoders_get(i, &out[i].enc);
    }
    xSemaphoreGive(s_lock);
}
