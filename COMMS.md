# COMMS: MQTT (laptop <-> ESP32)

El prefijo `barco` se cambia con `topic_prefix` en `esp32/secrets.ini`.

| Topic               | Direccion       | QoS | Contenido                  |
|---------------------|-----------------|-----|----------------------------|
| `barco/motor/cmd`   | laptop -> ESP32 | 0   | Setpoints o parada.        |
| `barco/motor/state` | ESP32 -> laptop | 0   | Estado de ambos, a 10 Hz.  |
| `barco/sonar/state` | ESP32 -> laptop | 0   | Un mensaje por medicion.   |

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
{"a":{"mode":"rpm","target":90.0,"duty_pct":86.0,"rpm_est":90.0,"timeout":false},
 "b":{"mode":"rpm","target":-70.0,"duty_pct":-81.0,"rpm_est":-70.0,"timeout":false},
 "ts_ms":14532}
```

| Campo      | Significado                                                 |
|------------|-------------------------------------------------------------|
| `target`   | Setpoint ya saturado (RPM o % segun `mode`).                |
| `duty_pct` | Duty aplicado, con signo (antes de `MOTOR_x_SIGN`).         |
| `rpm_est`  | RPM **estimadas** con la curva. No es una medicion.         |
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
