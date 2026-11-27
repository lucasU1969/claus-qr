# PINMAP (ESP32 DevKitC)

Los numeros viven en `esp32/include/pins.h`.

| Dispositivo      | Senal | GPIO     | Firmware | Notas                                    |
|------------------|-------|----------|----------|------------------------------------------|
| Driver, motor A  | ENA   | 25       | si       | PWM 20 kHz (LEDC). Quitar jumper.        |
| Driver, motor A  | IN1   | 26       | si       |                                          |
| Driver, motor A  | IN2   | 27       | si       |                                          |
| Driver, motor B  | IN3   | 32       | si       |                                          |
| Driver, motor B  | IN4   | 4        | si       |                                          |
| Driver, motor B  | ENB   | 33       | si       | PWM 20 kHz (LEDC). Quitar jumper.        |
| MPU-6050         | SCL   | 22       | no       | AD0 a GND: direccion 0x68.               |
| MPU-6050         | SDA   | 21       | no       |                                          |
| HC-SR04 1        | TRIG  | 18       | si       |                                          |
| HC-SR04 1        | ECHO  | 34       | si       | Solo entrada.                            |
| HC-SR04 2        | TRIG  | 19       | si       |                                          |
| HC-SR04 2        | ECHO  | 13       | si       |                                          |
| HC-SR04 3        | TRIG  | 23       | no       |                                          |
| HC-SR04 3        | ECHO  | 36 (VP)  | no       | Solo entrada. Sin instalar. Ver abajo.   |
| Divisor bateria  | -     | 35       | no       | ADC1_CH7 (ADC1 convive con WiFi).        |
| Buzzer           | -     | 16       | no       | Libre en WROOM; en WROVER lo usa PSRAM.  |

Los HC-SR04 se alimentan con 3.3 V de la ESP32 (sin divisor en ECHO). El
HC-SR04 clasico esta especificado para 5 V: confirmar que el modulo admite
3.3 V.

Errata del ESP32: GPIO36 puede ver pulsos espurios muy cortos en bajo cuando se
enciende el SAR ADC o con power save de WiFi (desactivado en este firmware). Al
leer el HC-SR04 3 por interrupcion, filtrar esos glitches.

Sentido de giro: comando positivo pone INx impar (IN1/IN3) en alto.
