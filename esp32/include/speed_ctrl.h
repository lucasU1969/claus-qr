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
