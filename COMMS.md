# COMMS: MQTT (laptop <-> ESP32)

El prefijo `barco` se cambia con `topic_prefix` en `esp32/secrets.ini`.

| Topic               | Direccion       | QoS | Contenido                  |
|---------------------|-----------------|-----|----------------------------|
| `barco/motor/cmd`   | laptop -> ESP32 | 0   | Setpoints o parada.        |
| `barco/motor/tune`  | laptop -> ESP32 | 0   | Ganancias del PI, lazo, registro. |
| `barco/motor/state` | ESP32 -> laptop | 0   | Estado de ambos, a 10 Hz.  |
| `barco/motor/log`   | ESP32 -> laptop | 0   | Lazo de velocidad a 100 Hz, a pedido. |
| `barco/sonar/state` | ESP32 -> laptop | 0   | Un mensaje por medicion.   |
| `barco/bat/state`   | ESP32 -> laptop | 0   | Bateria, a 1 Hz.           |
| `barco/imu/state`   | ESP32 -> laptop | 0   | Rumbo e inclinacion, 20 Hz.|
| `barco/telemetria`  | ESP32 -> laptop | 0   | Todo el barco, 10 Hz.      |
| `barco/fsm/cmd`     | laptop -> ESP32 | 0   | Ordenes a la FSM, o pedir el registro. |
| `barco/fsm/estado`  | ESP32 -> laptop | 0   | Estado de la FSM, retenido. |
| `barco/fsm/evento`  | ESP32 -> laptop | 0   | Cada transicion de la FSM. |
| `barco/fsm/registro`| ESP32 -> laptop | 0   | Ultimas 16 transiciones, a pedido. |
| `barco/conexion`    | ESP32 -> laptop | 1   | Conectado o no, retenido (last will). |
| `barco/nav/estado`  | ESP32 -> laptop | 0   | El navegador, a 5 Hz en `AUTO`. |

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
- **Solo se aplican en modo `RC`** (`{"orden":"rc"}` en `barco/fsm/cmd`); en
  cualquier otro estado se descartan, salvo `{"stop":true}`, que vale
  siempre. En `RC`, si el joystick tiene un stick movido, gana el joystick.
  `motores.sh` y `ensayo.py` piden `RC` solos al arrancar.
- Si se cae la conexion con el broker y MQTT era el que manejaba, los
  motores se detienen. Si manejaba el joystick, sigue.

## `barco/motor/state`

```json
{"a":{"mode":"rpm","target":90.0,"duty_pct":91.2,"duty_ff":86.0,"i":5.21,
      "lazo":"cerrado","rpm_est":90.0,"rpm":89.8,"pos":40960,"enc":"ok",
      "iman":"ok","trabado":false,"timeout":false},
 "b":{"mode":"rpm","target":-70.0,"duty_pct":-81.0,"duty_ff":-81.0,"i":0.00,
      "lazo":"abierto_falla","rpm_est":-70.0,"rpm":null,"pos":0,
      "enc":"sin_respuesta","iman":"ausente","trabado":false,"timeout":false},
 "pi":{"kp":0.2500,"ki":1.7000,"i_max":25.0,"tau_ref_ms":150,
       "lazo_pedido":true,"log":false},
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
| `pi`       | Las ganancias vigentes (las de `config.h`, o las de `barco/motor/tune`), si se pidio el lazo cerrado y si el registro a 100 Hz esta activado. |

## `barco/motor/tune`

Ajusta el lazo de velocidad en marcha, para sintonizar sin reflashear. Todas
las claves son opcionales (al menos una); las ganancias valen para los dos
motores. **No se guarda**: al reiniciar valen las de `config.h`. Un mensaje con
una clave desconocida, repetida o fuera de rango se descarta entero (y queda
un aviso en el monitor serie). Los mensajes retenidos se ignoran.

```json
{"kp":0.3,"ki":2.0,"i_max":25,"tau_ref_ms":150,"lazo":true,"log":true}
```

| Clave        | Tipo     | Rango      | Efecto                                       |
|--------------|----------|------------|----------------------------------------------|
| `kp`         | numero   | 0..10      | `SPEED_KP`: % de duty por RPM de error.      |
| `ki`         | numero   | 0..100     | `SPEED_KI`: % de duty por RPM y por segundo. |
| `i_max`      | numero   | 0..100     | `SPEED_I_MAX_PCT`.                           |
| `tau_ref_ms` | numero   | 0..5000    | `SPEED_REF_TAU_MS` (0 = sin modelo).         |
| `lazo`       | booleano |            | Pedir el lazo cerrado (`MOTOR_CLOSED_LOOP`). |
| `log`        | booleano |            | Activar el registro en `barco/motor/log`.    |

Cambiar las ganancias con el motor andando no produce saltos. Ejemplo:

```bash
mosquitto_pub -h localhost -t barco/motor/tune -m '{"kp":0.3,"ki":2}'
```

## `barco/motor/log`

Con el registro activado (`{"log":true}` en `barco/motor/tune`), una muestra
por ciclo de control (100 Hz), en lotes de ~5 cada 50 ms:

```json
{"seq":1234,"s":[[51230, 90.0,90.0,88.4,87.9,90.1,86.0,3.12,1, 0.0,0.0,0.0,null,0.0,0.0,0.00,1],
                 [51240, ...]]}
```

`seq` es el numero de la primera muestra del lote; las demas son
consecutivas, asi que un salto entre lotes son muestras perdidas. Cada muestra
es `[t_ms, <motor a>, <motor b>]`, con `t_ms` el tiempo del ESP32, y cada motor:

| Pos | Campo     | Significado                                                 |
|-----|-----------|-------------------------------------------------------------|
| 1   | `target`  | Lo pedido (RPM o % segun el modo).                          |
| 2   | `rpm_ref` | Referencia despues de la rampa (0 en modo `duty`).          |
| 3   | `rm`      | Modelo de referencia, con signo (0 sin lazo cerrado).       |
| 4   | `rpm`     | Medida; `null` si el encoder no da un dato valido.          |
| 5   | `duty`    | Aplicado.                                                   |
| 6   | `ff`      | De lazo abierto (la curva, o el comandado en modo `duty`).  |
| 7   | `i`       | Integrador del PI.                                          |
| 8   | `lazo`    | 0 abierto, 1 cerrado, 2 abierto_falla.                      |

El ESP32 guarda hasta 128 muestras (1.28 s) si el WiFi se demora; si se llena,
pisa las mas viejas. Lo lee y graba `scripts/ensayo.py`.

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

## `barco/fsm/cmd`

Una orden para la maquina de estados (ver `FSM.md`). Valen igual que las del
joystick; el origen queda como `mqtt` en el registro.

```json
{"orden": "rc"}
{"orden": "estop"}
{"orden": "registro"}
```

| `orden`    | Efecto                                                          |
|------------|-----------------------------------------------------------------|
| `rc`       | `ORDEN_RC`: manejo manual.                                      |
| `idle`     | `ORDEN_IDLE`: listo, motores parados.                           |
| `auto`     | `ORDEN_AUTO`: modo autonomo (si `puede_auto`).                  |
| `estop`    | `ORDEN_ESTOP`: parada de emergencia, a `SAFE`.                  |
| `reset`    | `ORDEN_RESET`: sale de `SAFE` a `IDLE` (si la causa lo permite). |
| `registro` | No es una orden: publica `barco/fsm/registro`.                  |

- Se rechaza el mensaje si el JSON es invalido, si hay otra clave ademas de
  `orden` o si el valor no es uno de la tabla (en minusculas).
- Una orden que no aplica en el estado actual se ignora; queda un aviso en
  el monitor serie y no aparece en `barco/fsm/evento`. Para saber si paso
  algo, mirar `barco/fsm/estado`.
- Los mensajes retenidos se ignoran. No publicar con `-r`.

```bash
mosquitto_pub -h <broker> -t barco/fsm/cmd -m '{"orden":"estop"}'
```

## `barco/fsm/estado`

El estado de la maquina de estados (ver `FSM.md`). Se publica retenido en
cada cambio: quien se suscribe recibe enseguida el ultimo. Si el broker no
esta, se manda al reconectar.

```json
{"estado":"SAFE","causa":"bateria","desde_ms":81234,"t_ms":81234}
```

| Clave      | Significado                                                       |
|------------|-------------------------------------------------------------------|
| `estado`   | `INIT`, `IDLE`, `RC`, `AUTO`, `ERROR` o `SAFE`.                   |
| `causa`    | En `ERROR` y `SAFE`: `estop`, `bateria`, `sensor`, `enlace`, `autonomo` o `sistema`. Si no, `ninguna`. |
| `desde_ms` | Cuando se entro al estado (ms desde el arranque del ESP32).       |
| `t_ms`     | Cuando se publico.                                                |

## `barco/fsm/evento`

Una transicion por mensaje, en el momento en que pasa. Tambien queda en un
registro con las ultimas 16 (`FSM_LOG_TRANSICIONES`).

```json
{"n":7,"t_ms":81234,"desde":"AUTO","hacia":"ERROR","evento":"BAT_CRITICA",
 "origen":"interno","causa":"bateria"}
```

| Clave    | Significado                                                         |
|----------|---------------------------------------------------------------------|
| `n`      | Numero de transicion desde el arranque. Un hueco es una perdida (por ejemplo, con MQTT desconectado). |
| `desde`, `hacia` | Estados. Iguales solo con una falla de sistema estando en `ERROR`. |
| `evento` | El evento que la produjo (lista en `FSM.md`).                       |
| `origen` | `interno`, `joystick`, `mqtt` o `navegador` (`AUTO_FALLA`).         |
| `causa`  | La causa despues de la transicion.                                  |

## `barco/fsm/registro`

Las ultimas 16 transiciones (`FSM_LOG_TRANSICIONES`), de la mas vieja a la
mas nueva, cuando se pide con `{"orden":"registro"}`. Sirve para reconstruir
un incidente aunque `barco/fsm/evento` se haya perdido (por ejemplo, si se
cayo el WiFi).

```json
{"t_ms":95000,"total":18,"transiciones":[
 {"n":3,"t_ms":2100,"desde":"INIT","hacia":"IDLE","evento":"AUTOTEST_OK",
  "origen":"interno","causa":"ninguna"},
 ...]}
```

| Clave          | Significado                                                 |
|----------------|-------------------------------------------------------------|
| `t_ms`         | Cuando se publico.                                          |
| `total`        | Transiciones desde el arranque. Si es mayor que 16, las primeras ya no estan. |
| `transiciones` | Cada una con las claves de `barco/fsm/evento`.              |

## `barco/conexion`

Si el barco esta conectado al broker. Retenido y con QoS 1: quien se suscribe
recibe enseguida el ultimo valor.

```json
{"conectado":true}
{"conectado":false}
```

- `true` lo publica el barco cada vez que se conecta.
- `false` es el last will: lo publica el broker si no sabe nada del barco en
  1.5 veces el keepalive (`MQTT_KEEPALIVE_S`, 5 s, o sea ~7.5 s). Pasa si se
  apaga, se reinicia o pierde el WiFi.
- Mientras diga `false`, el retenido de `barco/fsm/estado` es viejo.

Si se cae, el barco reintenta con backoff exponencial (de 1 s hasta 10 s) y
enseguida cuando vuelve el WiFi.

## `barco/nav/estado`

El navegador del modo autonomo (ver "Modo autonomo" en `FSM.md`), cada
`NAV_PUBLICAR_MS` (200 ms) mientras la FSM esta en `AUTO`. Fuera de `AUTO`
no se publica.

```json
{"fase":"vueltas","vueltas":3,"giro_vuelta_deg":140,"s_m":12.3,"conf":0.12,
 "ajuste":0.04,"odo_m":231.5,"v":0.30,"w":0.42,"dl":0.71,"df":null,
 "falla":"ninguna","descartes":0,"cruces":1,"t_s":412.6}
```

| Clave             | Significado                                                 |
|-------------------|-------------------------------------------------------------|
| `fase`            | `giro_busqueda`, `apuntar`, `avanzar`, `alinear`, `seguir`, `localizar`, `vueltas`, `cruzar_giro` o `cruzar`. |
| `vueltas`         | Vueltas completas alrededor de la isla desde que se entro a `AUTO`. |
| `giro_vuelta_deg` | En `vueltas`: cuanto lleva de la vuelta en curso (0..360). Si no, 0. |
| `s_m`, `conf`     | El filtro de la pared: punto mas probable (m a lo largo de la referencia) y probabilidad a +-1 m de el. |
| `ajuste`          | Cuanto explica la firma de la pared lo medido (0..1; -1 sin dato). Alto siguiendo la pared, bajo siguiendo la isla. |
| `odo_m`           | Recorrido estimado desde que se entro a `AUTO`.             |
| `v`, `w`          | Lo que pide el navegador: m/s y rad/s (> 0 a babor).        |
| `dl`, `df`        | Ultima medicion del sonar izquierdo y del delantero (m). `null` sin eco. |
| `falla`           | `ninguna`, `sin_hallazgo`, `bloqueado` o `busquedas`. Con una falla el navegador frena y la FSM pasa a `ERROR(AUTONOMO)`. |
| `descartes`       | Veces que, dando vueltas, vio que no era la isla.           |
| `cruces`          | Veces que cruzo desde la pared hacia la isla.               |
| `t_s`             | Segundos desde que se entro a `AUTO`.                       |

