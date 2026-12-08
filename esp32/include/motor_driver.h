// Acceso al puente H: IN1..IN4 por GPIO, ENA/ENB por PWM (LEDC).
#pragma once

#define MOTOR_COUNT 2   // 0 = motor A, 1 = motor B

// Configura pines y PWM. Deja ambos motores apagados.
void motor_driver_init(void);

// motor: 0 = A, 1 = B. duty_pct en -100..+100; 0 = motor libre.
void motor_driver_set(int motor, float duty_pct);
