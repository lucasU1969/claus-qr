// Task de FreeRTOS que corre los dos canales de motor cada CONTROL_PERIOD_MS.
// Es la unica que escribe en el driver. Las funciones son thread-safe.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "motor_cmd.h"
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

// ---- Ajuste en marcha (barco/motor/tune) ----

// Aplica los campos presentes. Las ganancias valen para los dos motores y no
// se guardan: al reiniciar vuelven las de config.h. Cambiarlas con el motor
// andando no produce saltos (el integrador esta en % de duty).
void motor_task_tune(const motor_tune_t *t);

typedef struct {
    speed_pi_params_t pi;      // las ganancias vigentes
    bool lazo_pedido;
    bool log;                  // registro a 100 Hz activado
} motor_tuning_t;
void motor_task_get_tuning(motor_tuning_t *out);

// ---- Registro a 100 Hz, para identificar y sintonizar ----
//
// Con el registro activado, cada ciclo de control guarda una muestra en un
// buffer circular de MOTOR_LOG_LEN. Si nadie las lee a tiempo se pisan las
// mas viejas: el salto en seq lo delata.
#define MOTOR_LOG_LEN 128

typedef struct {
    float target;    // lo pedido (RPM o % segun el modo)
    float rpm_ref;   // referencia despues de la rampa (0 en modo duty)
    float rm;        // modelo de referencia, con signo (0 sin lazo)
    float rpm;       // medida; NAN si el encoder no da un dato valido
    float duty;      // aplicado
    float ff;        // de lazo abierto (la curva, o el comandado en modo duty)
    float i;         // integrador
    uint8_t loop;    // speed_loop_state_t
} motor_log_motor_t;

typedef struct {
    uint32_t seq;    // consecutivo: un salto = muestras perdidas
    uint32_t t_ms;
    motor_log_motor_t m[MOTOR_COUNT];
} motor_log_sample_t;

// Copia hasta max muestras sin leer, de la mas vieja a la mas nueva, y las
// saca del buffer. Devuelve cuantas copio.
int motor_task_log_read(motor_log_sample_t *dst, int max);
