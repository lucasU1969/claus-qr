// Parametros de ajuste del control de motores.
#pragma once

// PWM sobre ENA/ENB (LEDC). 20 kHz queda fuera del rango audible.
#define PWM_FREQ_HZ            20000
#define PWM_RESOLUTION_BITS    10

// +1 / -1: invertir si con comando positivo el motor empuja hacia atras.
#define MOTOR_A_SIGN           (+1)
#define MOTOR_B_SIGN           (+1)

// Limite de duty aplicado al driver (%).
#define MOTOR_MAX_DUTY_PCT     100.0f

// Periodo de la task de control.
#define CONTROL_PERIOD_MS      10

// Rampas de aceleracion / desaceleracion.
#define RAMP_RPM_PER_S         200.0f
#define RAMP_DUTY_PER_S        150.0f

// Tiempo minimo detenido antes de invertir el sentido de giro.
#define REVERSE_HOLD_MS        200

// Sin comando nuevo durante este tiempo, el motor se detiene.
#define CMD_TIMEOUT_MS         1000

// Periodo de publicacion del estado por MQTT.
#define STATE_PERIOD_MS        100
