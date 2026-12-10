// Logica pura de un canal de motor: curva duty <-> RPM, rampa, pausa al
// invertir y timeout de comando. Sin dependencias de ESP-IDF: se testea en la
// PC (ver tests/).
//
// "rpm" es siempre una estimacion segun la curva calibrada. La velocidad
// medida por los encoders esta en encoders.h y todavia no se usa aca.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    float rpm;
    float duty_pct;
} curve_point_t;

typedef struct {
    const curve_point_t *points;   // rpm y duty estrictamente crecientes
    size_t               len;      // >= 1
} motor_curve_t;

typedef enum {
    MOTOR_MODE_RPM = 0,   // setpoint en RPM (usa la curva)
    MOTOR_MODE_DUTY,      // setpoint en duty % (para calibrar)
} motor_mode_t;

typedef struct {
    const motor_curve_t *curve;
    motor_mode_t mode;
    float    target;        // con signo, ya saturado; unidad segun mode
    float    ramped;        // setpoint despues de la rampa
    uint32_t last_cmd_ms;
    bool     armed;         // hay un comando vigente
    bool     timed_out;     // se detuvo por falta de comandos
    int      last_dir;      // sentido del ultimo giro (-1, 0, +1)
    uint32_t last_run_ms;   // ultimo instante con el motor alimentado
} motor_channel_t;

typedef struct {
    float duty_pct;   // con signo, a aplicar en el driver
    float rpm_est;    // con signo, estimada con la curva
    // Referencia para el lazo de velocidad: el setpoint en RPM despues de la
    // rampa y de la pausa al invertir, con signo. Arrancando, pasa por valores
    // menores que la rpm minima de la curva (el duty ya es el de arranque).
    // 0 en modo duty, que no tiene referencia de velocidad.
    float rpm_ref;
} motor_output_t;

// Duty para una velocidad (modulo). rpm <= 0 -> 0; fuera de la curva satura.
float curve_duty_from_rpm(const motor_curve_t *c, float rpm);

// Velocidad estimada para un duty (modulo). Bajo el arranque -> 0.
float curve_rpm_from_duty(const motor_curve_t *c, float duty_pct);

void motor_channel_init(motor_channel_t *ch, const motor_curve_t *curve);

// Fija un setpoint y renueva el timeout. En modo RPM, un valor no nulo se
// satura al rango [rpm minima, rpm maxima] de la curva.
void motor_channel_command(motor_channel_t *ch, motor_mode_t mode,
                           float value, uint32_t now_ms);

// Parada inmediata, sin rampa.
void motor_channel_stop(motor_channel_t *ch);

// Avanza un periodo de control y devuelve lo que hay que aplicar.
motor_output_t motor_channel_step(motor_channel_t *ch,
                                  uint32_t now_ms, uint32_t dt_ms);
