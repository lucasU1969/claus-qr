# COMMS: MQTT (laptop <-> ESP32)

El prefijo `barco` se cambia con `topic_prefix` en `esp32/secrets.ini`.

| Topic               | Direccion       | QoS | Contenido                  |
|---------------------|-----------------|-----|----------------------------|
| `barco/motor/cmd`   | laptop -> ESP32 | 0   | Setpoints o parada.        |
| `barco/motor/state` | ESP32 -> laptop | 0   | Estado de ambos, a 10 Hz.  |
| `barco/sonar/state` | ESP32 -> laptop | 0   | Un mensaje por medicion.   |
| `barco/bat/state`   | ESP32 -> laptop | 0   | Bateria, a 1 Hz.           |
| `barco/imu/state`   | ESP32 -> laptop | 0   | Rumbo e inclinacion, 20 Hz.|
| `barco/telemetria`  | ESP32 -> laptop | 0   | Todo el barco, 10 Hz.      |

## `barco/motor/cmd`

| Clave              | Tipo   | Efecto                                          |
|--------------------|--------|-------------------------------------------------|
| `rpm_a`, `rpm_b`   | numero | Setpoint en RPM, con signo. 0 frena en rampa.   |
| `duty_a`, `duty_b` | numero | Duty -100..100 (calibracion).                   |
| `stop`             | `true` | Parada inmediata de ambos. Ignora lo demas.     |

```json
{"rpm_a": 90, "rpm_b": -70}
{"duty_a": 80}
{"stop": true}
```

- **Hay que reenviar el comando**: cada motor se detiene si pasa 1 s sin recibir
  un setpoint propio (recomendado: 5 Hz). Un mensaje con solo `rpm_a` no
  mantiene vivo al motor B.
- Un |RPM| no nulo se satura al rango de la curva del motor.
- Se rechaza el mensaje entero si el JSON es invalido, un valor no es numero,
  hay `rpm_x` y `duty_x` para el mismo motor o no hay ninguna clave conocida.
- Los mensajes retenidos se ignoran. No publicar con `-r`.
- Si se cae la conexion con el broker, los motores se detienen.

## `barco/motor/state`

```json
{"a":{"mode":"rpm","target":90.0,"duty_pct":91.2,"duty_ff":86.0,"i":5.21,
      "lazo":"cerrado","rpm_est":90.0,"rpm":89.8,"pos":40960,"enc":"ok",
      "iman":"ok","trabado":false,"timeout":false},
 "b":{"mode":"rpm","target":-70.0,"duty_pct":-81.0,"duty_ff":-81.0,"i":0.00,
      "lazo":"abierto_falla","rpm_est":-70.0,"rpm":null,"pos":0,
      "enc":"sin_respuesta","iman":"ausente","trabado":false,"timeout":false},
 "ts_ms":14532}
```

| Campo      | Significado                                                 |
|------------|-------------------------------------------------------------|
| `target`   | Setpoint ya saturado (RPM o % segun `mode`).                |
| `duty_pct` | Duty aplicado, con signo (antes de `MOTOR_x_SIGN`).         |
| `duty_ff`  | Duty de lazo abierto: el de la curva en modo `rpm` (el feedforward del PI), el comandado en modo `duty`. Con el lazo abierto es igual a `duty_pct`. |
| `i`        | Integrador del PI (% de duty): lo que le falta (> 0) o sobra (< 0) a la curva en ese punto. 0 con el lazo abierto. Pegado en +-`SPEED_I_MAX_PCT`: la curva esta muy mal o el motor no llega. |
| `lazo`     | `cerrado` (actua el PI), `abierto` (no se pidio, o el motor esta en modo `duty`) o `abierto_falla` (se pidio, pero un encoder no sirve; los dos motores usan la curva). |
| `rpm_est`  | RPM **estimadas** con la curva. No es una medicion.         |
| `rpm`      | RPM **medidas** por el encoder, con signo. `null` si el encoder no da un dato valido. |
| `pos`      | Odometria del eje de salida, en cuentas (4096 por vuelta), desde el arranque. |
| `enc`      | `ok`, `iniciando`, `sin_respuesta` (no contesta por I2C), `sin_iman` o `deshabilitado`. |
| `iman`     | `ok`, `debil` / `fuerte` (mide, pero ajustar la distancia) o `ausente`. |
| `trabado`  | `true` si hay duty alto y el eje no gira (`ENC_STALL_*` en `config.h`). |
| `timeout`  | `true` si el motor se detuvo por falta de comandos.         |

## `barco/sonar/state`

Los sonares habilitados se miden por turnos de 60 ms (con dos, ~8 Hz cada uno).

```json
{"id":1,"status":"ok","mm":500,"echo_us":2915,"seq":42,"ts_ms":14532}
```

| `status`         | Significado                                                  |
|------------------|--------------------------------------------------------------|
| `ok`             | Distancia valida en `mm`.                                    |
| `sin_eco`        | ECHO nunca subio: cableado, alimentacion o sensor.           |
| `fuera_de_rango` | Sin obstaculo, o fuera de 20..4000 mm. `mm` es 0.            |
| `eco_trabado`    | ECHO ya estaba en alto antes de disparar.                    |

## `barco/bat/state`

Tension de las baterías, una vez por segundo (`BAT_PUBLISH_MS`).

```json
{"v":7.84,"pct":72,"nivel":"ok","pin_mv":1600,"ts_ms":14532}
```

Donde:
| Clave    | Significado                                                        |
|----------|--------------------------------------------------------------------|
| `v`      | Tension del pack (V), filtrada.                                    |
| `pct`    | Carga **aproximada**. Con los motores andando marca de menos.      |
| `nivel`  | `ok`, `baja` (< 7.0 V), `critica` (< 6.6 V) o `sin_bateria` (< 5.5 V: ESP32 por USB).       |
| `pin_mv` | Tension en GPIO35, sin filtrar. Sirve para revisar el divisor.     |

El nivel cambia solo si se sostiene 3 s (`BAT_HOLD_MS`), y para volver a uno
mejor hay que superar el umbral por 0.15 V. Umbrales en `config.h`.

## `barco/imu/state`

MPU-6050, a 20 Hz (`IMU_PUBLISH_MS`).

```json
{"rumbo":92.4,"giro_dps":-0.3,"roll":1.2,"pitch":-0.8,"estado":"ok","ts_ms":14532}
```

| Clave      | Significado                                                       |
|------------|-------------------------------------------------------------------|
| `rumbo`    | Grados girados desde el arranque, 0..360, crece hacia estribor. **Relativo**: deriva unos grados por minuto. |
| `giro_dps` | Velocidad de giro (grad/s), > 0 hacia estribor.                   |
| `roll`     | Escora (grados), > 0 estribor abajo.                              |
| `pitch`    | Cabeceo (grados), > 0 proa arriba.                                |
| `estado`   | `iniciando`, `calibrando` (no mover el barco), `ok` o `falla`.    |

Al arrancar calibra el giroscopio ~1 s: si el barco se mueve, repite. Los ejes
del barco salen de `IMU_FORWARD` / `IMU_UP` en `config.h`.

## `barco/telemetria`

Todo el barco en un mensaje, a periodo fijo (`TELEM_PERIOD_MS`, 10 Hz). Los
topics de cada sensor siguen publicandose igual.

```json
{"seq":1234,"ts_ms":123456,
 "motor":{"a":{"mode":"rpm","target":90.0,"rpm_ref":90.0,"rm":89.7,"duty":91.2,
               "rpm":89.8,"lazo":"cerrado","enc":"ok","trabado":false,"timeout":false},
          "b":{"mode":"duty","target":0.0,"rpm_ref":0.0,"rm":0.0,"duty":0.0,
               "rpm":null,"lazo":"abierto_falla","enc":"sin_respuesta",
               "trabado":false,"timeout":true}},
 "sonar":[{"id":1,"estado":"ok","mm":512,"edad_ms":40},
          {"id":2,"estado":"ok","mm":830,"edad_ms":100}],
 "bat":{"v":7.84,"pct":72,"nivel":"ok","edad_ms":60},
 "imu":{"rumbo":92.4,"giro_dps":-0.3,"roll":1.2,"pitch":-0.8,"estado":"ok","edad_ms":4}}
```

(En el mensaje real va todo en una linea.)

| Clave     | Significado                                                        |
|-----------|--------------------------------------------------------------------|
| `seq`     | Numero de mensaje, sube de a 1. Un hueco es un mensaje perdido (tambien los que se descartan con MQTT desconectado); si baja, el ESP32 se reinicio. |
| `ts_ms`   | Cuando se armo el mensaje (ms desde el arranque del ESP32).        |
| `edad_ms` | Hace cuanto se midio ese dato. -1: todavia no hay dato (`estado`/`nivel` en `sin_datos`). Una edad que crece indica un sensor que dejo de actualizar. |
| `sonar`   | Solo los sonares habilitados.                                      |
| `target`  | Lo pedido, en RPM o en % de duty segun `mode`.                     |
| `rpm_ref` | La referencia en RPM despues de la rampa (0 en modo `duty`).       |
| `rm`      | La salida del modelo de referencia: lo que el motor deberia estar girando. El PI corrige `rm - rpm`: para sintonizar, graficar `rm` contra `rpm` (no `target`, que incluye la rampa y el tiempo de respuesta del motor). 0 sin lazo cerrado. |

El resto de los campos significa lo mismo que en el topic de cada sensor.
`scripts/telemetria.py` graba el topic y resume si llega estable.
