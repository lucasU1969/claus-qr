# claus-qr: barco autonomo, control de motores

Primera etapa: control **independiente** de los dos motores DC por WiFi y
lectura de dos sonares, con un
ESP32 (ESP-IDF + FreeRTOS, PlatformIO). Basado en las practicas S04 (puente H,
PWM, rampa, watchdog), S07/S09 (logica separada y testeable, tasks), S10 (WiFi,
MQTT, JSON) y S11 (motor por MQTT, curva duty -> RPM).

## Alcance: lazo abierto

El setpoint en RPM se convierte a duty con una curva calibrada por motor, y la
telemetria informa `rpm_est` (estimada). Cada motor tiene un encoder magnetico
AS5600 en el eje de salida que **mide** la velocidad (`rpm`), pero todavia no
se usa para controlar: cambios de carga o de bateria modifican la velocidad
real sin que el control lo corrija. Comparar `rpm` con `rpm_est` muestra
cuanto se equivoca la curva.

La curva incluida (`esp32/include/motor_calibration.h`) es **provisoria**: sale
del motor de la practica 11. Hay que calibrar antes de confiar en las RPM.

## Estructura

```
esp32/include/   pines, parametros (config.h), curvas (motor_calibration.h)
esp32/src/
  motor_logic.c              curva, rampa, inversion, timeout (sin hardware)
  cmd_parser.c               JSON de comandos (sin hardware)
  motor_driver.c             GPIO + PWM (LEDC)
  motor_task.c               task de control a 100 Hz
  wifi_only.c, mqtt_link.c   conectividad
  motor_cmd_subscriber.c     barco/motor/cmd
  motor_state_publisher.c    barco/motor/state a 10 Hz
  sonar_logic.c              eco -> distancia (sin hardware)
  sonar_task.c               HC-SR04 por interrupciones
  sonar_publisher.c          barco/sonar/state
  bat_logic.c                tension -> nivel y carga (sin hardware)
  bat_monitor.c              ADC de la bateria, barco/bat/state
  i2c_buses.c                los dos buses I2C, compartidos por los sensores
  enc_logic.c                angulo -> odometria y velocidad, traba (sin hardware)
  as5600.c                   driver I2C del AS5600
  encoders.c                 los dos encoders: lectura en la task de control
  mpu6050.c                  driver I2C del MPU-6050 (de la practica 3)
  imu_logic.c                ejes, calibracion, rumbo, roll/pitch (sin hardware)
  imu_monitor.c              IMU a 100 Hz, barco/imu/state
  estado_barco.c             foto de todos los sensores, con la edad de cada dato
  telemetria.c               barco/telemetria a 10 Hz
  joy_logic.c                joystick -> duty: armado, mezcla (sin hardware)
  joystick.c                 joystick de PS4 por Bluetooth (Bluepad32)
scripts/instalar_bluepad32.sh  baja Bluepad32 a esp32/components/
scripts/motores.sh           envia un setpoint desde la laptop
scripts/sonar_stats.py       resumen de las mediciones de los sonares
scripts/telemetria.py        graba barco/telemetria y mide si llega estable
tests/                       tests en la PC
```

Ver `PINMAP.md` (cableado) y `COMMS.md` (topics y payloads).

## Antes de energizar

- Quitar los jumpers **ENA y ENB** del modulo L298N.
- GND comun entre ESP32, driver, sensores y bateria.
- Pull-down de 10 kOhm en ENA (G25) y ENB (G33): los pines flotan mientras el
  ESP32 arranca o se flashea.
- Los HC-SR04 se alimentan con 3.3 V, asi que ECHO va directo al GPIO. Si
  alguno pasa a 5 V, su ECHO necesita divisor a 3.3 V.
- La entrada G35 no puede superar 3.3 V con la bateria llena.
- Primera prueba sin helices o con el barco sujeto.

El firmware asume un puente H tipo L298N (ENx con PWM, INx de direccion).

## Quickstart

```
scripts/instalar_bluepad32.sh          # una vez: Bluetooth para el joystick
cd esp32
cp secrets.ini.example secrets.ini     # WiFi e IP de la laptop
pio run -t upload && pio device monitor
```

En la laptop, con Mosquitto escuchando en la red (puerto 1883):

```
mosquitto_sub -t 'barco/motor/state' -v          # telemetria
scripts/motores.sh rpm 90 70                     # A a 90 RPM, B a 70 RPM
scripts/motores.sh duty 80 0                     # solo A, 80 % de duty
mosquitto_pub -t barco/motor/cmd -m '{"stop":true}'
```

### Con joystick de PS4

El joystick se conecta directo al ESP32 por Bluetooth (Bluepad32). Funciona 
aunque no haya WiFi ni broker: si `secrets.ini` no esta configurado, el 
ESP32 arranca solo con el joystick.

1. Con el ESP32 encendido, mantener **PS + SHARE** hasta que la luz parpadee
   rapido. Se conecta solo y la luz queda **roja** (desarmado). El
   emparejamiento no se guarda: cada vez que se reinicia el ESP32 o se
   desconecta el joystick hay que repetir PS + SHARE.
2. Soltar los sticks y apretar **X**: vibra y la luz pasa a **verde** (armado).
3. Stick izquierdo adelante/atras, stick derecho gira.
4. **O** o **PS** frenan y desarman.

Ajustes en `config.h` (seccion joystick): `JOY_DUTY_MIN` (duty con el que
arrancan los motores, medirlo con `motores.sh duty`), `JOY_DUTY_MAX`,
`JOY_MODE_TANK` (un stick por motor) y `JOY_SWAP_MOTORS` (si gira al reves).

Se acepta un solo joystick. Mientras no haya ninguno conectado. No usar el 
joystick y `motores.sh` a la vez: los dos mandan comandos y se pisan.

Con Bluetooth activo el WiFi usa power save, asi que la latencia de MQTT 
sube un poco.

El broker anonimo permite que cualquiera en la red maneje el barco: usar una red
propia, o un broker con usuario (`mqtt://usuario:clave@ip:1883`).

## Verificacion en banco

1. Al bootear, ningun motor gira y el monitor muestra la IP y `sub a barco/motor/cmd`.
2. `motores.sh duty 85 0` mueve solo el motor A; `duty 0 85`, solo el B.
3. Con comando positivo ambos empujan hacia adelante. Si no, cambiar
   `MOTOR_A_SIGN` / `MOTOR_B_SIGN` en `config.h`.
4. Ctrl-C en el script detiene los motores.
5. Cortar el WiFi o el broker con los motores girando: se detienen en ~1 s.
6. `motores.sh rpm -90 -90` partiendo de positivo: frena, pausa e invierte.

## Calibracion

Por cada motor, con la helice **en el agua** y la bateria del barco:

1. Subir `duty` desde 50 % de a 1-2 % hasta que arranque (primer punto).
2. Medir las RPM con tacometro optico (o video en camara lenta de una marca en
   el eje) cada 5 % hasta 100 %.
3. Volcar los pares `{rpm, duty}` en `motor_calibration.h`, en orden creciente
   en ambas columnas (descartar puntos de la meseta que repitan rpm).
4. Reflashear y comprobar un setpoint intermedio.

Si la helice rinde distinto en reversa, la curva unica por motor va a dar error
en ese sentido.

## Prueba de sonares

Listo para sensores 1 y 2. Parámetros en [text](esp32/include/config.h).

## Prueba de bateria

1. Antes de conectar el divisor a GPIO35, medir con el multimetro la tension
   del punto medio con la bateria llena: tiene que ser menor a 3.1 V.
2. Poner en `config.h` los valores de `BAT_R_TOP_OHM` y `BAT_R_BOTTOM_OHM`
   que esten soldados (por defecto 39k / 10k).
3. En el monitor aparece cada 10 s `bateria: ok 7.84 V (72 %), pin 1600 mV`
   (y enseguida si cambia el nivel). Con el interruptor apagado y el ESP32
   por USB, marca `sin_bateria`.
4. Medir el pack con el multimetro y poner en `BAT_CAL_FACTOR` la division
   (multimetro / ESP32). Reflashear y comprobar que coinciden.

## Prueba de IMU

1. Al arrancar, con el barco quieto: `MPU-6050 listo` y `bias del
   giroscopio`. Si aparece `la gravedad no cae sobre IMU_UP`, el montaje no
   coincide con `IMU_FORWARD` / `IMU_UP` en `config.h`.
2. Quieto 1 minuto: el rumbo cambia menos de ~2 grados.
3. Girar el barco 90 grados a estribor: el rumbo sube ~90. A babor, baja.
4. Inclinar a estribor: `roll` positivo. Levantar la proa: `pitch` positivo.

## Prueba de encoders

Cableado en `PINMAP.md` (alimentar a 3.3 V, DIR a GND, pull-ups de 4.7k en el
bus 1). Para probar uno solo, poner el otro en 0 en `ENC_x_ENABLED`.

1. Sin encoders conectados: `encoder: A: sin respuesta en el bus 0` una sola
   vez, y el resto del barco anda igual.
2. Conectados: `A: listo (iman ok, AGC ...)`. Si dice `debil` o `fuerte`,
   acercar o alejar el iman (centrado sobre el chip, a 0.5-3 mm). `sin_iman`:
   no lo detecta.
3. Cada `ENC_DIAG_LOG_MS` aparece `A: ang ... rpm ... pos ...`. Girar el eje a
   mano: el angulo recorre 0..4095 sin saltos (~1024 por cuarto de vuelta) y
   `pos` suma 4096 por vuelta.
4. `scripts/motores.sh duty 85 0`: se mueve solo el encoder A, y `rpm` sale
   **positiva**. Si sale negativa, cambiar `ENC_A_SIGN`. Lo mismo con B.
5. Con los motores girando, `err` no deberia crecer. Si crece, hay ruido en
   el bus: cables mas cortos y lejos de los del motor, pull-ups mas fuertes.
6. La IMU sigue andando (comparte el bus 0 con el encoder A).
7. Comparar con `mosquitto_sub -t barco/motor/state`: en modo `rpm`, la
   diferencia entre `rpm` (medida) y `rpm_est` (curva) es el error de la
   curva. Con el encoder se puede recalibrar `motor_calibration.h` sin
   tacometro: subir el duty de a pasos y anotar la `rpm` medida.

## Telemetria

Todo el barco llega junto en `barco/telemetria` a 10 Hz (formato en
`COMMS.md`). Para grabarlo y ver si llega estable:

```
scripts/telemetria.py --segundos 60 --csv datos/telemetria.csv
```

Informa la frecuencia recibida, el jitter (en el ESP32 y en la llegada a la
laptop), los mensajes perdidos y cuantas veces cada sensor tuvo un dato viejo.
El CSV sirve para graficar.

## Tests

```
make -C tests
```

Usa el cJSON del ESP-IDF instalado por PlatformIO (compilar el firmware una vez
antes, o pasar `IDF=/ruta/al/esp-idf`).

## Pendiente

Cerrar el lazo de velocidad con los encoders (PI con la curva como
feedforward), tercer HC-SR04, compensar el duty con la tension de la
bateria, buzzer y navegacion.
