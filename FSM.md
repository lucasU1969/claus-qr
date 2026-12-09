# FSM: modos de operacion del barco

La maquina de estados es la unica que decide quien comanda los motores. El
joystick, MQTT y el navegador del modo autonomo no llaman a `motor_task`:
mandan ordenes o intenciones a la FSM, y la FSM aplica la que corresponde al
estado actual.

## Estados

| Estado  | Que hace                                                   | Motores                     |
|---------|------------------------------------------------------------|-----------------------------|
| `INIT`  | Autotest al arrancar: bateria, encoders, IMU y sonares con datos frescos. | stop |
| `IDLE`  | Listo, esperando una orden.                                | stop                        |
| `RC`    | Manejo manual.                                             | joystick, o MQTT si el joystick esta en reposo |
| `AUTO`  | Modo autonomo.                                             | navegador                   |
| `ERROR` | Registra la causa y aplica la reaccion de la falla. Dura un tick y pasa a `SAFE`. | stop |
| `SAFE`  | Trabado hasta un reset del operador.                       | stop                        |

`IDLE` es el reposo normal. `SAFE` es el reposo despues de una falla o de una
parada de emergencia, y solo sale con un reset.

`AUTO` es un solo estado para la FSM. Sus fases (esperar la largada, buscar
la isla, dar vueltas, volver a la base) son del navegador: ver "Modo
autonomo".

Un encoder caido no es un estado: `motor_task` pasa solo a lazo abierto con
la curva (ver "Lazo de velocidad" en el README). La FSM lo registra y lo
publica, pero no cambia de estado.

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> IDLE: autotest ok
    INIT --> ERROR: falla critica

    IDLE --> RC: orden rc [puede_rc]
    RC --> IDLE: orden idle
    IDLE --> AUTO: orden auto [puede_auto]
    RC --> AUTO: orden auto [puede_auto]

    AUTO --> AUTO: bateria baja / orden volver / sin enlaces (pide volver)
    AUTO --> IDLE: el navegador llego a la base / orden idle
    AUTO --> RC: override / orden rc

    IDLE --> ERROR: falla
    RC --> ERROR: falla
    AUTO --> ERROR: falla
    ERROR --> SAFE

    IDLE --> SAFE: estop
    RC --> SAFE: estop
    AUTO --> SAFE: estop
    SAFE --> IDLE: orden reset [la causa lo permite]
```

## Eventos

Las ordenes valen igual vengan del joystick o de MQTT (`barco/fsm/cmd`). El
origen solo se guarda en el registro de transiciones.

| Evento                      | Origen                                                    |
|-----------------------------|-----------------------------------------------------------|
| `ORDEN_RC`                  | joystick o MQTT                                           |
| `ORDEN_IDLE`                | joystick o MQTT                                           |
| `ORDEN_AUTO`                | joystick o MQTT                                           |
| `ORDEN_VOLVER`              | joystick o MQTT                                           |
| `ORDEN_ESTOP`               | joystick o MQTT                                           |
| `ORDEN_RESET`               | joystick o MQTT                                           |
| `OVERRIDE`                  | un stick del joystick pasa `FSM_OVERRIDE_UMBRAL`          |
| `AUTOTEST_OK`               | fin del autotest sin fallas criticas                      |
| `AUTOTEST_FALLA`            | fin del autotest con una falla critica                    |
| `BAT_BAJA`                  | la bateria pasa a `BAT_LOW`                               |
| `BAT_CRITICA`               | la bateria pasa a `BAT_CRITICAL`                          |
| `FALLA_SENSOR`              | IMU o sonar sin datos por mas de su edad maxima           |
| `FALLA_SISTEMA`             | bus I2C muerto, task colgada                              |
| `ENLACES_PERDIDOS`          | se perdieron el joystick y MQTT                           |
| `AUTO_FIN`                  | navegador: llego a la base                                |
| `AUTO_FALLA`                | navegador: no puede seguir (timeout, reflejo sostenido)   |
| `TICK`                      | la task, en cada periodo                                  |

Los eventos de condicion (bateria, sensores, enlaces) se generan por flanco a
partir de la foto de `estado_barco_get()`: se disparan una vez, cuando la
condicion aparece.

## Transiciones

| #  | Desde                    | Evento                           | Guarda                         | Accion                         | Hacia                    |
|----|--------------------------|----------------------------------|--------------------------------|--------------------------------|--------------------------|
| 1  | `INIT`                   | `AUTOTEST_OK`                    |                                | marcar fallas no criticas      | `IDLE`                   |
| 2  | `INIT`                   | `AUTOTEST_FALLA`                 |                                | causa = falla del autotest     | `ERROR(SISTEMA)`         |
| 3  | `IDLE`                   | `ORDEN_RC`                       | `puede_rc`                     |                                | `RC`                     |
| 4  | `IDLE`, `RC`             | `ORDEN_AUTO`                     | `puede_auto`                   |                                | `AUTO`                   |
| 5  | `RC`, `AUTO`             | `ORDEN_IDLE`                     |                                |                                | `IDLE`                   |
| 6  | `RC`                     | `ENLACES_PERDIDOS`               |                                |                                | `ERROR(ENLACE)`          |
| 7  | `AUTO`                   | `OVERRIDE`, `ORDEN_RC`           |                                |                                | `RC`                     |
| 8  | `AUTO`                   | `BAT_BAJA`, `ORDEN_VOLVER`, `ENLACES_PERDIDOS` | todavia no pidio volver | pedir volver al navegador  | `AUTO`                   |
| 9  | `AUTO`                   | `AUTO_FIN`                       |                                |                                | `IDLE`                   |
| 10 | `AUTO`                   | `AUTO_FALLA`                     |                                |                                | `ERROR(AUTONOMO)`        |
| 11 | `AUTO`                   | `FALLA_SENSOR`                   |                                |                                | `ERROR(SENSOR)`          |
| 12 | `IDLE`, `RC`, `AUTO`     | `BAT_CRITICA`                    |                                |                                | `ERROR(BATERIA)`         |
| 13 | todos                    | `FALLA_SISTEMA`                  |                                | pisa cualquier otra causa      | `ERROR(SISTEMA)`         |
| 14 | todos salvo `ERROR`, `SAFE` | `ORDEN_ESTOP`                 |                                | causa = `ESTOP`                | `SAFE`                   |
| 15 | `ERROR(*)`               | `TICK`                           |                                | reaccion del subtipo           | `SAFE`                   |
| 16 | `SAFE`                   | `ORDEN_RESET`                    | la causa lo permite            | reconocer la falla             | `IDLE`                   |

Un evento que no tiene fila para el estado actual se ignora (y se registra
como ignorado si es una orden).

**Volver.** La fila 8 no cambia de estado: deja el pedido `volver` para el
navegador, que hace la maniobra y avisa con `AUTO_FIN` al llegar. Asi la
regla de seguridad (cuando hay que volver) es de la FSM, aunque la maniobra
sea del navegador. El pedido se hace una sola vez y se borra al salir de
`AUTO`.

**Prioridad.** Si en un mismo tick hay varios eventos, se procesan en este
orden: `ORDEN_ESTOP` > `FALLA_SISTEMA` > `BAT_CRITICA` > `FALLA_SENSOR` >
`OVERRIDE` > el resto, en orden de llegada. Gana el primero que aplica una
fila y los demas se descartan. Un evento sin fila para el estado actual, o
con la guarda en contra, no cuenta. La excepcion es la fila 8: pedir volver
no cambia de estado, asi que despues se siguen procesando los demas eventos
(para no perder, por ejemplo, un `AUTO_FIN` del mismo tick). Por eso hay a
lo sumo dos transiciones por tick, y `ERROR` dura siempre al menos un tick.

### Guardas

- `puede_rc`: hay algun enlace (joystick conectado o MQTT conectado). Si la
  orden viene del joystick, los sticks tienen que estar en reposo.
- `puede_auto`:
  - IMU, sonar izquierdo y sonar delantero con datos frescos.
  - Bateria en `BAT_OK` (con `BAT_ABSENT`, por ejemplo con USB en la mesa, no).
  - Enlace con la PC vivo. Se pide solo para entrar a `AUTO`, no para seguir.

## Fallas

`ERROR` tiene un subtipo por falla. Siempre termina en `SAFE`; el subtipo
decide que queda bloqueado despues del reset.

| Subtipo           | Causas                                                     | Despues del reset             |
|-------------------|------------------------------------------------------------|-------------------------------|
| `ERR_BATERIA`     | bateria critica                                            | `RC` si, `AUTO` no            |
| `ERR_SENSOR`      | IMU o sonar caido estando en `AUTO`                        | `AUTO` hasta que vuelva       |
| `ERR_ENLACE`      | sin joystick ni MQTT estando en `RC`                       | nada                          |
| `ERR_AUTONOMO`    | el navegador no puede seguir                               | nada                          |
| `ERR_SISTEMA`     | autotest critico, bus I2C muerto, task colgada             | no hay reset: hay que reiniciar |

**Fallas por flanco.** Los eventos de falla se disparan cuando la condicion
aparece, no mientras dura. Asi, con bateria critica en medio del estanque se
puede resetear y traer el barco en `RC` sin que la fila 12 lo mande otra vez
a `SAFE`: la falla no se repite hasta que la bateria se recupere y vuelva a
caer. `puede_auto` sigue bloqueado mientras la condicion siga activa, porque
la guarda mira el estado actual de los sensores y la bateria.

Una falla de sistema pisa cualquier otra causa, tambien en `ERROR` y en
`SAFE`: si no, un reset despues de una parada de emergencia la dejaria pasar.
La parada de emergencia, en cambio, no actua en `ERROR` ni en `SAFE`, para no
pisar la causa de una falla.

**Autotest.** Solo es critica la bateria sin lectura: sin ella no se sabe si
se puede manejar. El resto se informa en el log, pero no frena el arranque:

- un encoder caido deja el lazo abierto, como en marcha (`motor_task` pasa
  solo a la curva). Uno deshabilitado en `config.h` no cuenta como falla;
- una IMU o un sonar caidos bloquean `AUTO` (por `puede_auto`).

Los motores no se pueden revisar sin moverlos, asi que no entran.

El autotest termina en cuanto todo da bien. Si algo falla o sigue sin datos,
espera hasta `FSM_AUTOTEST_MS` (los encoders y la IMU se reintentan solos) y
ahi decide. Si mientras tanto hubo una parada de emergencia, una falla
critica igual llega, como `FALLA_SISTEMA`.

**Por ahora** `FALLA_SISTEMA` sale solo del autotest. Detectar un bus I2C
muerto o una task colgada en marcha queda para despues.

## Enlaces

| Situacion                          | `RC`                                   | `AUTO`                                  |
|------------------------------------|----------------------------------------|-----------------------------------------|
| Se pierde el WiFi o el broker      | sigue con el joystick                  | sigue                                   |
| Se pierde el joystick              | sigue con MQTT                         | sigue (el override queda por MQTT)      |
| Se pierden los dos                 | `ERROR(ENLACE)`                        | pide volver                             |

En `AUTO` el barco solo vuelve por su cuenta con bateria baja o sin ningun
enlace.

El WiFi y el broker se reconectan solos, con backoff exponencial
(`WIFI_BACKOFF_*`, `MQTT_BACKOFF_*` en `config.h`). Que se cayo el broker se
nota recien cuando falla el keepalive (`MQTT_KEEPALIVE_S`, 5 s): hasta ahi
el enlace MQTT cuenta como vivo. Del lado de la laptop, `barco/conexion`
pasa a `{"conectado":false}` (last will) si el broker deja de saber del
barco.

## Ordenes por MQTT y joystick

`barco/fsm/cmd` acepta una orden por mensaje en cualquier estado (formato en
`COMMS.md`).

**Arbitraje de los motores.** El joystick y `barco/motor/cmd` no llaman a
`motor_task`: piden con `fsm_task_motor()`, y el arbitro (`fsm_arbitrar()`)
decide con el estado:

- Fuera de `RC` se descarta todo, salvo la parada (`{"stop":true}`), que se
  acepta siempre.
- En `RC` manda el joystick mientras tenga un stick fuera de la zona muerta.
  Si no, manda `barco/motor/cmd`. Cuando el joystick vuelve al reposo, se
  frena una vez: si no, su ultimo comando seguiria hasta el timeout de los
  motores. Despues, MQTT puede volver a mandar.
- En cada transicion que cambia quien manda (`fsm_motores()`), la task frena
  los motores. Lo hace con el mismo mutex que el arbitro, asi un comando que
  llega justo en ese momento ya ve el estado nuevo.
- Si se pierde el joystick o MQTT, se frena solo si era el que manejaba. El
  otro puede seguir.

Mientras no exista el navegador, en `AUTO` los motores quedan parados.

**Joystick.** Cada boton manda su orden al apretarlo (flanco). Si se
aprietan varios juntos, la parada va primero. La luz muestra el estado y el
joystick vibra en cada cambio:

| Boton    | Orden          |
|----------|----------------|
| X        | `ORDEN_RC`     |
| O        | `ORDEN_IDLE`   |
| PS       | `ORDEN_ESTOP`  |
| Triangulo| `ORDEN_AUTO`   |
| R1       | `ORDEN_VOLVER` |
| OPTIONS  | `ORDEN_RESET`  |

| Estado          | Luz      |
|-----------------|----------|
| `INIT`          | blanca   |
| `IDLE`          | azul     |
| `RC`            | verde    |
| `AUTO`          | violeta  |
| `ERROR`, `SAFE` | roja     |

Las ordenes propias del navegador (por ejemplo, largar) se definen junto con
sus fases.

## Modo autonomo

Para la FSM, `AUTO` es un estado donde manda el navegador. La FSM decide
cuando se entra (`puede_auto`), cuando se sale (override, orden, falla,
`AUTO_FIN`) y cuando hay que volver (fila 8). Todo lo demas es del
navegador, que se desarrolla aparte:

- sus fases: esperar la largada quieto (y calibrar el bias del giroscopo),
  buscar la isla, dar vueltas, volver a la base;
- la orden de largar y sus condiciones;
- el reflejo para no chocar la isla ni la pared;
- avisar `AUTO_FALLA` si no puede seguir (por ejemplo, si no encuentra la
  isla a tiempo o el reflejo dura demasiado).

Las vueltas son en sentido antihorario, con la isla a la izquierda.

## Registro de transiciones

Cada transicion:

- se loguea con `ESP_LOGI`;
- se publica en `barco/fsm/evento` como `{t_ms, desde, hacia, evento, origen, causa}`;
- se guarda en un buffer circular con las ultimas `FSM_LOG_TRANSICIONES`
  (16). `{"orden":"registro"}` en `barco/fsm/cmd` lo publica entero en
  `barco/fsm/registro`, para reconstruir un incidente. Cuando se
  llena, se pisa la mas vieja; un contador cuenta todas las transiciones
  desde el arranque, para saber cuantas se perdieron.

Cada registro tiene `{t_ms, desde, hacia, evento, origen, causa, accion}`.
Un pedido de volver queda como una transicion de `AUTO` a `AUTO` con
`accion = volver`.

El estado actual (y si hay un pedido de volver) se publica retenido en
`barco/fsm/estado`.

## Implementacion

- **`fsm_logic.c`**: C puro, sin ESP-IDF, con tests en la PC
  (`tests/test_fsm_logic.c`). Recibe un evento y las entradas, devuelve el
  estado nuevo y las salidas. No bloquea nunca.
- **La tabla de transiciones** es un arreglo `static const` de filas
  `{desde, evento, guarda, hacia, causa, accion}`, donde `desde` es una
  mascara de estados. En el ESP32 queda en flash, no en RAM. La busqueda es
  lineal: con ~20 filas a 50 Hz no se nota. Un test verifica que no haya dos
  filas para el mismo estado y evento.
- **Las acciones** de la columna "Accion" son acciones de entrada al estado
  nuevo y las ejecuta la task (o el navegador) al ver la transicion. La
  tabla solo guarda la causa al entrar a `ERROR` o `SAFE` y el pedido de
  volver.
- **`fsm_procesar()`** recibe todos los eventos de un tick, los aplica con
  la prioridad de arriba y devuelve las transiciones que hubo, para que la
  task las registre y las publique. `fsm_registro_*` es el buffer circular.
- **`fsm_flancos()`**, **`fsm_autotest()`** y **`fsm_arbitrar()`** tambien
  son logica pura: los
  flancos de las condiciones y la decision del autotest se prueban en la PC.
- **`fsm_task.c`**: el adaptador. Corre a 50 Hz (prioridad 7, debajo del
  control de motores). En cada tick:
  1. toma la foto del barco (`estado_barco_get()`), del joystick y de MQTT y
     arma las entradas de las guardas;
  2. en `INIT`, corre el autotest;
  3. saca las ordenes de la cola (`fsm_task_orden()`, que no bloquea);
  4. agrega los eventos de flanco y el `TICK`;
  5. llama a `fsm_procesar()`, guarda las transiciones en el registro, las
     loguea y las publica, y avisa las ordenes ignoradas;
  6. si cambio quien manda los motores, los frena.
- Si la task de la FSM se cuelga, `motor_task` frena los motores solo por
  `CMD_TIMEOUT_MS`.

## Constantes en `config.h`

| Constante                | Que es                                         |
|--------------------------|------------------------------------------------|
| `FSM_PERIOD_MS`          | periodo de la task (20 ms)                     |
| `FSM_LOG_TRANSICIONES`   | largo del registro de transiciones (16)        |
| `FSM_COLA_ORDENES`       | ordenes que pueden esperar entre dos ticks     |
| `FSM_OVERRIDE_UMBRAL`    | stick que saca de `AUTO` (0.5 del recorrido)   |
| `FSM_IMU_EDAD_MAX_MS`    | edad maxima de la IMU para `puede_auto`        |
| `FSM_SONAR_EDAD_MAX_MS`  | edad maxima de los sonares para `puede_auto`   |
| `FSM_SONAR_IZQ`, `FSM_SONAR_FRENTE` | que sonar mira a cada lado          |
| `FSM_AUTOTEST_MS`        | tiempo maximo del autotest                     |
