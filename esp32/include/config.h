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

// ---- Joystick de PS4 (Bluetooth, Bluepad32) ----

// Duty con el que arranca el motor y duty con el stick a fondo. 
// El recorrido del stick se reparte entre los dos.
#define JOY_DUTY_MIN           50.0f
#define JOY_DUTY_MAX           100.0f

// Zona muerta de cada eje (fraccion del recorrido): los sticks no vuelven
// exactamente a cero.
#define JOY_DEADZONE           0.10f
// Despues de mezclar, un motor con menos de esto queda parado.
#define JOY_MIX_EPS            0.05f

// 0 = arcade (stick izq. adelante/atras, stick der. gira).
// 1 = tanque (stick izq. motor A, stick der. motor B).
#define JOY_MODE_TANK          0

// 1 = intercambiar motores A y B, si el barco gira al reves.
#define JOY_SWAP_MOTORS        0

// Periodo minimo entre comandos (el joystick reporta mucho mas rapido).
#define JOY_SEND_PERIOD_MS     20

// 1 = imprime en el monitor lo que llega del joystick y el duty que se manda
// (dos veces por segundo)..
#define JOY_DEBUG_LOG          1
