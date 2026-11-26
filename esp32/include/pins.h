// Conexionado del barco (ESP32 DevKitC). Ver PINMAP.md.
#pragma once

// Driver puente H (canal A y canal B)
#define PIN_MOTOR_A_EN    25   // ENA (PWM)
#define PIN_MOTOR_A_IN1   26
#define PIN_MOTOR_A_IN2   27
#define PIN_MOTOR_B_EN    33   // ENB (PWM)
#define PIN_MOTOR_B_IN1   32   // IN3
#define PIN_MOTOR_B_IN2   4    // IN4

// Reservados: cableados pero todavia sin firmware.
#define PIN_I2C_SCL       22   // MPU-6050 (AD0 a GND -> 0x68)
#define PIN_I2C_SDA       21
#define PIN_US1_TRIG      18   // HC-SR04 1
#define PIN_US1_ECHO      34
#define PIN_US2_TRIG      19   // HC-SR04 2
#define PIN_US2_ECHO      13
#define PIN_US3_TRIG      23   // HC-SR04 3
#define PIN_US3_ECHO      36   // VP
#define PIN_VBAT_SENSE    35   // divisor resistivo (ADC1_CH7)
#define PIN_BUZZER        16
