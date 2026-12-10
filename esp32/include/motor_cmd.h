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

// Ajuste del lazo de velocidad en marcha (barco/motor/tune). Cada campo se
// aplica solo si su set_* esta en true. No se guarda: al reiniciar valen los
// de config.h.
typedef struct {
    bool  set_kp, set_ki, set_i_max, set_tau_ref;
    float kp;           // % de duty por RPM de error
    float ki;           // % de duty por RPM y por segundo
    float i_max;        // |integrador| maximo (% de duty)
    float tau_ref_ms;   // modelo de referencia; 0 = sin modelo
    bool  set_lazo;
    bool  lazo;         // pedir (o no) el lazo cerrado
    bool  set_log;
    bool  log;          // muestras a 100 Hz por barco/motor/log
} motor_tune_t;
