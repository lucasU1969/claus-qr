# claus-qr: barco autonomo, control de motores

Primera etapa: control **independiente** de los dos motores DC por WiFi y
lectura de dos sonares, con un
ESP32 (ESP-IDF + FreeRTOS, PlatformIO). Basado en las practicas S04 (puente H,
PWM, rampa, watchdog), S07/S09 (logica separada y testeable, tasks), S10 (WiFi,
MQTT, JSON) y S11 (motor por MQTT, curva duty -> RPM).

## Alcance: lazo abierto o cerrado

El setpoint en RPM se convierte a duty con una curva calibrada por motor, y la
telemetria informa `rpm_est` (estimada). Cada motor tiene un encoder magnetico
AS5600 en el eje de salida que **mide** la velocidad (`rpm`).

Por defecto el control es en **lazo abierto**: solo la curva, y cambios de
carga o de bateria modifican la velocidad real sin que nadie lo corrija.
Comparar `rpm` con `rpm_est` muestra cuanto se equivoca la curva. Con el
**lazo cerrado** activado (ver "Lazo de velocidad"), un PI por motor corrige
el duty de la curva con la velocidad medida.

La curva incluida (`esp32/include/motor_calibration.h`) es **provisoria**: sale
del motor de la practica 11. Hay que calibrar antes de confiar en las RPM.

## Estructura

```
esp32/include/   pines, parametros (config.h), curvas (motor_calibration.h),
                 firma de la pared del lago (mapa_ref.h, generada)
esp32/src/
  motor_logic.c              curva, rampa, inversion, timeout (sin hardware)
  cmd_parser.c               JSON de comandos (sin hardware)
  motor_driver.c             GPIO + PWM (LEDC)
  motor_task.c               task de control a 100 Hz
  speed_ctrl.c               PI de velocidad y cuando cerrar el lazo (sin hardware)
  wifi_only.c, mqtt_link.c   conectividad: reconexion con backoff, last will
  backoff.c                  espera exponencial entre reintentos (sin hardware)
  motor_cmd_subscriber.c     barco/motor/cmd
  motor_state_publisher.c    barco/motor/state a 10 Hz
  motor_log_publisher.c      barco/motor/log: el lazo a 100 Hz, a pedido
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
  joy_logic.c                joystick: botones -> ordenes, sticks -> duty (sin hardware)
  joystick.c                 joystick de PS4 por Bluetooth (Bluepad32, task propia)
  fsm_logic.c                maquina de estados: tabla y guardas (sin hardware)
  fsm_task.c                 maquina de estados a 50 Hz: eventos, autotest, barco/fsm/*
  nav_logic.c                navegador del modo autonomo y velocidad -> RPM (sin hardware)
  nav_task.c                 navegador a 20 Hz en AUTO, barco/nav/estado
scripts/instalar_bluepad32.sh  baja Bluepad32 a esp32/components/
scripts/motores.sh           envia un setpoint desde la laptop
scripts/sonar_stats.py       resumen de las mediciones de los sonares
scripts/telemetria.py        graba barco/telemetria y mide si llega estable
scripts/ensayo.py            ensayos de los motores: signo, curva, escalon, lazo
scripts/gen_mapa.py          Lago.dxf -> esp32/include/mapa_ref.h
scripts/calibrar_nav.py      mide las constantes del navegador (RPM por m/s y por rad/s)
scripts/environment.yml      entorno de conda para los scripts de Python
Lago.dxf                     plano del lago, en metros
tests/                       tests en la PC
```

Ver `PINMAP.md` (cableado), `COMMS.md` (topics y payloads) y `FSM.md` (modos de
operacion).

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

Los comandos de motor solo se aplican en modo `RC` (ver `FSM.md`).
`motores.sh` lo pide solo; a mano: `mosquitto_pub -t barco/fsm/cmd -m
'{"orden":"rc"}'`. Si el barco quedo en `SAFE`, antes `{"orden":"reset"}`.

### Con joystick de PS4

El joystick se conecta directo al ESP32 por Bluetooth (Bluepad32). Funciona 
aunque no haya WiFi ni broker: si `secrets.ini` no esta configurado, el 
ESP32 arranca solo con el joystick.

1. Con el ESP32 encendido, mantener **PS + SHARE** hasta que la luz parpadee
   rapido. Se conecta solo y la luz muestra el estado de la maquina de
   estados: **azul** en `IDLE`. El emparejamiento no se guarda: cada vez que
   se reinicia el ESP32 o se desconecta el joystick hay que repetir PS + SHARE.
2. Soltar los sticks y apretar **X** (modo `RC`): vibra y la luz pasa a
   **verde**.
3. Stick izquierdo adelante/atras, stick derecho gira.
4. **O** frena y vuelve a `IDLE`.
5. **PS** es la parada de emergencia: luz **roja** (`SAFE`). Para salir,
   **OPTIONS** (vuelve a `IDLE`).

Triangulo pide el modo autonomo (ver "Modo autonomo" en `FSM.md`). En
`AUTO`, mover un stick (override) o **X** vuelve a `RC`.

Ajustes en `config.h` (seccion joystick): `JOY_DUTY_MIN` (duty con el que
arrancan los motores, medirlo con `motores.sh duty`), `JOY_DUTY_MAX`,
`JOY_MODE_TANK` (un stick por motor) y `JOY_SWAP_MOTORS` (si gira al reves).

Se acepta un solo joystick. Con un stick movido, el joystick le gana a
`barco/motor/cmd` (`motores.sh`); al soltarlo, frena y MQTT vuelve a mandar.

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

## Lazo de velocidad

Un PI por motor, con la curva como feedforward: la curva da casi todo el duty
y el PI corrige lo que la curva no explica (bateria, carga, diferencias entre
motores). Compara la velocidad medida contra un modelo de como deberia
responder el motor (`rm`, la referencia filtrada con `SPEED_REF_TAU_MS`), asi
no confunde el tiempo de respuesta normal del motor con un error. Detalle en
`esp32/include/speed_ctrl.h`; parametros en `config.h`, seccion "Lazo de
velocidad".

**Antes de activarlo**, pasar la "Prueba de encoders", sobre todo el signo:
con `ENC_x_SIGN` al reves el PI empuja para el lado equivocado y satura.

Activarlo: `MOTOR_CLOSED_LOOP 1` en `config.h`, o en marcha con
`{"lazo":true}` en `barco/motor/tune` (no se guarda; desde el firmware,
`motor_task_set_closed_loop(true)`). Solo actua en modo `rpm`: el joystick y
`motores.sh duty` siguen en lazo abierto. El lazo se cierra para los dos
motores o para ninguno: si un encoder falla o el motor queda trabado, los dos
vuelven a la curva en el mismo ciclo (`lazo: abierto_falla`), y se vuelve a
cerrar cuando los dos llevan `SPEED_REENTER_MS` sanos.

Primera prueba (barco sujeto o sin helices, despues en el agua):

1. Al arrancar, en `barco/motor/state`, `lazo` pasa de `abierto_falla` a
   `cerrado` en ~0.5 s.
2. `scripts/motores.sh rpm 90 90`: la `rpm` medida de los dos motores llega a
   90 y se queda ahi. `i` muestra cuanto le falta (o sobra) a la curva.
3. Desconectar un encoder: los dos motores pasan a `abierto_falla` a la vez y
   siguen con la curva. Al reconectarlo, a los `SPEED_REENTER_MS` vuelve a
   `cerrado`.
4. `scripts/ensayo.py lazo` (ver "Ensayos de los motores"): graba a 100 Hz y
   grafica `rm` contra `rpm` de cada motor (no `target`: incluye la rampa y el
   tiempo de respuesta del motor, y hace parecer error lo que no lo es).

| Sintoma | Causa probable | Que hacer |
|---|---|---|
| `i` pegado en +-`SPEED_I_MAX_PCT` | La curva esta muy mal, o el motor no llega a esa velocidad | Recalibrar la curva, o pedir menos |
| `rpm` oscila alrededor de `rm` | Ganancias altas | Bajar `kp` y `ki` |
| `rpm` va atras de `rm` y tarda en alcanzarla | Ganancias bajas | Subirlas |
| Sobrepico al terminar la rampa | `SPEED_REF_TAU_MS` menor que el tiempo de respuesta real del motor | Subirlo |
| Duty al 100 % y `rpm` en sentido contrario | Signo del encoder | Cambiar `ENC_x_SIGN` |

Las ganancias de `config.h` son **provisorias**: salen de simular un motor de
primer orden con la curva provisoria. Los valores reales salen de identificar
el motor en el agua (`scripts/ensayo.py escalon`). Las ganancias se prueban en
marcha con `barco/motor/tune` y, cuando andan, se copian a `config.h`
(`SPEED_KP`, `SPEED_KI`, `SPEED_I_MAX_PCT`, `SPEED_REF_TAU_MS`).

Volver atras: `MOTOR_CLOSED_LOOP 0` y reflashear. Con el lazo abierto el duty
es exactamente el de la curva, como antes de que existiera el PI.

## Ensayos de los motores

`scripts/ensayo.py` manda la secuencia de setpoints, activa el registro a
100 Hz (`barco/motor/log`), graba `datos/<ensayo>_<fecha>.csv` (con un `.json`
al lado: parametros y ganancias) y un `.png`, y analiza:

| Ensayo    | Que hace                                   | Que da                          |
|-----------|--------------------------------------------|---------------------------------|
| `signo`   | Duty positivo en cada motor por separado   | Si `ENC_x_SIGN` esta bien, encoders cruzados, motor que no gira |
| `curva`   | Barrido de duty (40..100 %, de a 5)        | Tabla para `motor_calibration.h` y el duty de arranque |
| `escalon` | Escalones de duty (80 <-> 95 %)            | K, tau y retardo de cada motor, y las ganancias sugeridas |
| `lazo`    | Escalones de RPM con el lazo cerrado       | Sobrepico, establecimiento, error final, saturacion, y un diagnostico |

```
conda env create -f scripts/environment.yml     # una vez
conda activate claus-qr
scripts/ensayo.py signo
scripts/ensayo.py lazo --kp 0.3 --ki 2 --tau-ref 150
scripts/ensayo.py analizar datos/escalon_20261209_101500.csv --lambda 1.5
```

Cada ensayo acepta `--motores a|b|ab` y `--espera` (segundos por paso);
`scripts/ensayo.py <ensayo> -h` lista el resto. Ctrl-C para los motores. Las
ganancias que manda `lazo` quedan puestas hasta reiniciar el ESP32.

## Telemetria

Todo el barco llega junto en `barco/telemetria` a 10 Hz (formato en
`COMMS.md`). Para grabarlo y ver si llega estable:

```
scripts/telemetria.py --segundos 60 --csv datos/telemetria.csv
```

Informa la frecuencia recibida, el jitter (en el ESP32 y en la llegada a la
laptop), los mensajes perdidos y cuantas veces cada sensor tuvo un dato viejo.
El CSV sirve para graficar.

## Modo autonomo

El barco busca la isla desde donde este y da vueltas antihorarias a su
alrededor hasta que se lo corta (detalle en `FSM.md`, "Modo autonomo"):

1. Calibrar `NAV_RPM_POR_MPS` y `NAV_RPM_POR_RADPS` con
   `scripts/calibrar_nav.py` (son provisorias).
2. Con los dos sonares y la IMU andando y la bateria en `ok`, apretar
   **Triangulo** o mandar `{"orden":"auto"}` a `barco/fsm/cmd`.
3. Seguir `barco/nav/estado` (`mosquitto_sub -t barco/nav/estado`): fase,
   vueltas, distancias.
4. Para cortar: un stick (pasa a `RC`), **O** (`IDLE`) o **PS** (`SAFE`).

Con bateria baja pasa solo a `RC`, para traerlo a mano.

## Tests

```
make -C tests
```

Usa el cJSON del ESP-IDF instalado por PlatformIO (compilar el firmware una vez
antes, o pasar `IDF=/ruta/al/esp-idf`).

## Pendiente

Identificar los motores en el agua y sintonizar el lazo de velocidad,
recalibrar las curvas con los encoders, detectar encoders con mediciones
implausibles (lejos de la curva durante un rato), compensar el duty con la
tension de la bateria, buzzer, calibrar el navegador en el agua y mejorar su
comportamiento con otros barcos.
