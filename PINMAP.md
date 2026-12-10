# PINMAP (ESP32 DevKitC)

Los numeros viven en `esp32/include/pins.h`.

| Dispositivo      | Señal | GPIO     | Firmware | Notas                                    |
|------------------|-------|----------|----------|------------------------------------------|
| Driver, motor A  | ENA   | 25       | si       | PWM 20 kHz (LEDC). Quitar jumper.        |
| Driver, motor A  | IN1   | 26       | si       |                                          |
| Driver, motor A  | IN2   | 27       | si       |                                          |
| Driver, motor B  | IN3   | 32       | si       |                                          |
| Driver, motor B  | IN4   | 4        | si       |                                          |
| Driver, motor B  | ENB   | 33       | si       | PWM 20 kHz (LEDC). Quitar jumper.        |
| I2C bus 0        | SDA   | 21       | si       | MPU-6050 (0x68) + AS5600 motor A (0x36). |
| I2C bus 0        | SCL   | 22       | si       | MPU-6050: AD0 a GND.                     |
| I2C bus 1        | SDA   | 14       | si       | AS5600 motor B (0x36). Pull-up 4.7k.     |
| I2C bus 1        | SCL   | 17       | si       | Pull-up 4.7k.                            |
| HC-SR04 1        | TRIG  | 18       | si       |                                          |
| HC-SR04 1        | ECHO  | 34       | si       | Solo entrada.                            |
| HC-SR04 2        | TRIG  | 19       | si       |                                          |
| HC-SR04 2        | ECHO  | 13       | si       |                                          |
| HC-SR04 3        | TRIG  | 23       | si       |                                          |
| HC-SR04 3        | ECHO  | 36 (VP)  | si       | Solo entrada. Ver abajo.                 |
| Divisor bateria  | -     | 35       | si       | 39k / 10k + 100 nF. ADC1 (convive c/WiFi)|
| Buzzer           | -     | 16       | no       | Libre en WROOM; en WROVER lo usa PSRAM.  |

Los dos AS5600 (encoder magnetico, uno por motor, en el eje de salida) tienen
la direccion fija 0x36: por eso van en buses distintos. El bus 0 usa los
pull-ups del GY-521; el bus 1 necesita 4.7k a 3.3 V en SDA y SCL (los internos
del ESP32 son muy debiles). En cada AS5600, DIR a GND (si queda al aire, el
sentido de giro cambia solo). Alimentar a 3.3 V: con 5 V, los pull-ups del
modulo ponen SDA/SCL a 5 V, y el ESP32 no lo tolera. Para 3.3 V el chip
necesita VDD5V y VDD3V3 unidos (algunos modulos lo traen hecho, otros tienen
un puente para soldar). El iman (diametral) va centrado sobre el chip, a
0.5-3 mm.

Los HC-SR04 se alimentan con 3.3 V de la ESP32 (sin divisor en ECHO). El
HC-SR04 clasico esta especificado para 5 V: confirmar que el modulo admite
3.3 V.

Errata del ESP32: GPIO36 puede ver pulsos espurios de ~80 ns en bajo cuando se
enciende el SAR ADC (la bateria lo usa) o con power save de WiFi (activado: lo
exige el Bluetooth del joystick). La interrupcion del ECHO lee el nivel del pin
en cada flanco, y para entonces el pulso ya paso, asi que no corta la medicion.

Sentido de giro: comando positivo pone INx impar (IN1/IN3) en alto.
