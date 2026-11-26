// Task de FreeRTOS que corre los dos canales de motor cada CONTROL_PERIOD_MS.
// Es la unica que escribe en el driver. Las funciones son thread-safe.
#pragma once

#include <stdbool.h>
#include "cmd_parser.h"

typedef struct {
    motor_mode_t mode;
    float        target;
    float        duty_pct;
    float        rpm_est;
    bool         timed_out;
} motor_status_t;

// Inicializa driver y canales (motores apagados) y lanza la task.
void motor_task_start(void);

void motor_task_apply(const motor_cmd_t *cmd);
void motor_task_stop_all(void);
void motor_task_get_status(motor_status_t out[MOTOR_COUNT]);
