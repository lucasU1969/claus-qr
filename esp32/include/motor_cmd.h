// Comando para los motores: lo que acepta motor_task_apply(), venga de donde
// venga (MQTT, joystick, y mas adelante la maquina de estados). Cada fuente lo
// arma a su manera (cmd_parser desde el JSON, joy_logic desde los sticks); los
// motores no saben de donde vino.
#pragma once

#include <stdbool.h>
#include "motor_logic.h"    // motor_mode_t
#include "motor_driver.h"   // MOTOR_COUNT

typedef struct {
    bool stop;                       // parada inmediata de ambos
    bool set[MOTOR_COUNT];           // trae setpoint para el motor
    motor_mode_t mode[MOTOR_COUNT];
    float value[MOTOR_COUNT];
} motor_cmd_t;
