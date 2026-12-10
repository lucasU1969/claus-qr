// Lazo de velocidad de un motor: PI con la curva duty <-> RPM como
// feedforward, modelo de referencia y anti-windup por integracion
// condicional. Sin dependencias de ESP-IDF: se testea en la PC (ver tests/).
//
//   ref  = max(|rpm_ref|, rpm minima de la curva)   (0 si rpm_ref es 0)
//   rm   = ref filtrada con tau_ref: lo que el motor deberia estar girando
//   meas = sentido(rpm_ref) * rpm_medida
//   e    = rm - meas
//   duty = clamp(ff(ref) + Kp*e + I, 0, duty_max), con el signo de rpm_ref
//
// Modelo de referencia: el feedforward ya lleva el motor a ref, pero el motor
// tarda ~tau en llegar. Comparando la medicion contra ref, el PI veria ese
// retraso como error, lo integraria, y al terminar la rampa se pasaria. Contra
// rm solo ve lo que la curva no explica. Con tau_ref en 0, rm = ref.
//
// El PI controla el modulo en el sentido que decide la rampa
// (motor_channel_step): nunca invierte el giro.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "motor_logic.h"

typedef struct {
    float kp;          // % de duty por RPM de error
    float ki;          // % de duty por RPM de error y por segundo
    float i_max;       // |I| maximo (% de duty): cuanto se puede apartar de la curva
    float duty_max;    // techo del duty (%)
    float tau_ref_s;   // constante de tiempo del modelo de referencia; 0 = sin modelo
} speed_pi_params_t;

typedef struct {
    float i;           // integrador (% de duty)
    int   dir;         // sentido del ultimo paso: -1, 0, +1

    float rm;          // salida del modelo de referencia (modulo, RPM)

    // Ultimo paso, para telemetria y tests.
    float ref;         // referencia efectiva (modulo, RPM)
    float e;           // error (RPM)
    float ff;          // duty de la curva (%)
    float p;           // termino proporcional (%)
    bool  saturated;   // el duty quedo recortado a 0 o a duty_max
} speed_pi_t;

void speed_pi_reset(speed_pi_t *pi);

// Un periodo de control. rpm_ref y meas_rpm con signo; dt_s en segundos.
// Devuelve el duty con signo, a aplicar en lugar del de la curva.
float speed_pi_step(speed_pi_t *pi, const speed_pi_params_t *prm,
                    const motor_curve_t *curve, float rpm_ref,
                    float meas_rpm, float dt_s);

// ---- Cuando se cierra el lazo ----
//
// Para los dos motores o para ninguno: si un motor quedara en lazo cerrado y
// el otro en abierto, ante el mismo setpoint girarian distinto y el barco se
// desviaria solo, justo cuando hay una falla. Se cierra solo si se pide y los
// dos encoders estan sanos (dato valido y motor no trabado) hace al menos
// SPEED_REENTER_MS: un encoder que falla a ratos no hace que el lazo se abra y
// se cierre a cada rato. Cuando algo falla, se abre en el mismo ciclo.

typedef enum {
    SPEED_LOOP_OPEN = 0,     // no se pidio lazo cerrado
    SPEED_LOOP_CLOSED,
    SPEED_LOOP_OPEN_FAULT,   // se pidio, pero un encoder no sirve (o se esta
                             // esperando SPEED_REENTER_MS despues de una falla)
} speed_loop_state_t;

typedef struct {
    speed_loop_state_t state;
    bool     healthy;        // los encoders estaban sanos en el ultimo paso
    uint32_t healthy_since_ms;
} speed_loop_gate_t;

void speed_loop_gate_init(speed_loop_gate_t *g);

// requested: se quiere el lazo cerrado (configuracion o maquina de estados).
// enc_ok[i]: el encoder del motor i da un dato valido y el motor no esta
// trabado. Devuelve el estado, que vale para todos los motores.
speed_loop_state_t speed_loop_gate_update(speed_loop_gate_t *g, bool requested,
                                          const bool enc_ok[], int n,
                                          uint32_t now_ms);

const char *speed_loop_state_name(speed_loop_state_t s);

// ---- Que duty aplicar en cada motor ----
//
// Lazo cerrado (gate CLOSED) y motor en modo rpm: el duty del PI. Si no, el
// de la curva (out->duty_pct, el de lazo abierto) y el PI queda reseteado, asi
// que al cerrarse arranca sin salto: integrador en 0 y el modelo de
// referencia desde la velocidad medida. En *motor_loop deja el estado de este
// motor: el del gate, salvo que con el lazo cerrado un motor en modo duty
// esta abierto.
float speed_ctrl_duty(speed_pi_t *pi, const speed_pi_params_t *prm,
                      const motor_curve_t *curve, speed_loop_state_t gate,
                      motor_mode_t mode, const motor_output_t *out,
                      float meas_rpm, float dt_s,
                      speed_loop_state_t *motor_loop);
