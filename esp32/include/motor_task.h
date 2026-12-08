// Task de FreeRTOS que corre los dos canales de motor cada CONTROL_PERIOD_MS.
// Es la unica que escribe en el driver. Las funciones son thread-safe.
#pragma once

#include <stdbool.h>
#include "cmd_parser.h"
#include "encoders.h"

typedef struct {
    motor_mode_t mode;
    float        target;
    float        duty_pct;
    float        rpm_est;     // estimada con la curva
    bool         timed_out;
    encoder_status_t enc;     // rpm medida (enc.rpm, valida si enc.valid)
    bool         stalled;     // duty alto y el eje quieto (enc_stall_update)
} motor_status_t;

// Inicializa driver, canales (motores apagados) y encoders, y lanza la task.
// i2c_buses_init() tiene que haber corrido antes.
void motor_task_start(void);

void motor_task_apply(const motor_cmd_t *cmd);
void motor_task_stop_all(void);
void motor_task_get_status(motor_status_t out[MOTOR_COUNT]);
