// Task de FreeRTOS que corre los dos canales de motor cada CONTROL_PERIOD_MS.
// Es la unica que escribe en el driver. Las funciones son thread-safe.
#pragma once

#include <stdbool.h>
#include "cmd_parser.h"
#include "encoders.h"
#include "speed_ctrl.h"

typedef struct {
    motor_mode_t mode;
    float        target;
    float        duty_pct;    // el que se aplica, con signo
    float        duty_ff;     // el de lazo abierto: la curva en modo rpm (el
                              // feedforward del PI), el comandado en modo duty
    float        pi_i;        // integrador del PI (% de duty): lo que le falta
                              // (> 0) o sobra (< 0) a la curva. 0 sin lazo
    float        rpm_ref;     // referencia despues de la rampa (0 en modo duty)
    float        rpm_model;   // salida del modelo de referencia, con signo: lo
                              // que deberia girar el motor; el PI corrige
                              // rpm_model - rpm medida. 0 sin lazo
    float        rpm_est;     // estimada con la curva
    speed_loop_state_t loop;  // estado del lazo de este motor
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

// Pide (o deja de pedir) el lazo de velocidad cerrado. Arranca segun
// MOTOR_CLOSED_LOOP; la maquina de estados lo puede cambiar en marcha. Pedido
// no quiere decir cerrado: se cierra cuando los dos encoders estan sanos
// (motor_status_t.loop dice como quedo).
void motor_task_set_closed_loop(bool on);
bool motor_task_closed_loop_requested(void);
