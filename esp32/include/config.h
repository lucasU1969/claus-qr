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

// ---- Sonares HC-SR04 ----

// 1 = conectado. Habilitar el 3 cuando se instale (TRIG G23, ECHO G36).
#define SONAR_1_ENABLED        1
#define SONAR_2_ENABLED        1
#define SONAR_3_ENABLED        0

// Correccion en mm que se SUMA a cada medicion valida: el error que informa
// scripts/sonar_stats.py con el signo cambiado (si marca 10 mm de mas, -10).
#define SONAR_1_OFFSET_MM      0
#define SONAR_2_OFFSET_MM      0
#define SONAR_3_OFFSET_MM      0

// Se mide un sensor por turno, para que no escuchen el eco de otro.
#define SONAR_SLOT_MS          60
// Espera maxima del eco dentro del turno (menor que SONAR_SLOT_MS).
#define SONAR_ECHO_TIMEOUT_MS  40

// Rango util del sensor.
#define SONAR_MIN_MM           20
#define SONAR_MAX_MM           4000
