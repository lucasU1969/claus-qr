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

`AUTO` es un solo estado para la FSM. Sus fases (buscar la isla, dar
vueltas) son del navegador: ver "Modo autonomo".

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

    AUTO --> IDLE: orden idle
    AUTO --> RC: override / orden rc / bateria baja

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
| `AUTO_FALLA`                | navegador: no puede seguir (ver "Modo autonomo")          |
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
| 8  | `AUTO`                   | `BAT_BAJA`                       |                                |                                | `RC`                     |
| 9  | `AUTO`                   | `AUTO_FALLA`                     |                                |                                | `ERROR(AUTONOMO)`        |
| 10 | `AUTO`                   | `FALLA_SENSOR`                   |                                |                                | `ERROR(SENSOR)`          |
| 11 | `IDLE`, `RC`, `AUTO`     | `BAT_CRITICA`                    |                                |                                | `ERROR(BATERIA)`         |
| 12 | todos                    | `FALLA_SISTEMA`                  |                                | pisa cualquier otra causa      | `ERROR(SISTEMA)`         |
| 13 | todos salvo `ERROR`, `SAFE` | `ORDEN_ESTOP`                 |                                | causa = `ESTOP`                | `SAFE`                   |
| 14 | `ERROR(*)`               | `TICK`                           |                                | reaccion del subtipo           | `SAFE`                   |
| 15 | `SAFE`                   | `ORDEN_RESET`                    | la causa lo permite            | reconocer la falla             | `IDLE`                   |

Un evento que no tiene fila para el estado actual se ignora (y se registra
como ignorado si es una orden).

**Bateria baja.** En `AUTO` pasa a `RC` (fila 8): el barco no vuelve solo,
lo trae el operador. En `IDLE` y `RC` solo se avisa en el log y en la
telemetria.

**Prioridad.** Si en un mismo tick hay varios eventos, se procesan en este
orden: `ORDEN_ESTOP` > `FALLA_SISTEMA` > `BAT_CRITICA` > `FALLA_SENSOR` >
`OVERRIDE` > el resto, en orden de llegada. Gana el primero que aplica una
fila y los demas se descartan. Un evento sin fila para el estado actual, o
con la guarda en contra, no cuenta. Hay a lo sumo una transicion por tick,
asi que `ERROR` dura siempre al menos un tick.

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
puede resetear y traer el barco en `RC` sin que la fila 11 lo mande otra vez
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
| Se pierden los dos                 | `ERROR(ENLACE)`                        | sigue                                   |

En `AUTO` el barco no depende de los enlaces: sigue dando vueltas aunque se
pierdan los dos, y para cuando vuelve alguno (con una orden o con el
override).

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

- La parada (`{"stop":true}`) se acepta siempre.
- En `AUTO` manda solo el navegador (origen `NAVEGADOR`); el joystick y
  MQTT se descartan. El navegador se descarta en cualquier otro estado.
- En `IDLE`, `INIT`, `ERROR` y `SAFE` se descarta todo.
- En `RC` manda el joystick mientras tenga un stick fuera de la zona muerta.
  Si no, manda `barco/motor/cmd`. Cuando el joystick vuelve al reposo, se
  frena una vez: si no, su ultimo comando seguiria hasta el timeout de los
  motores. Despues, MQTT puede volver a mandar.
- En cada transicion que cambia quien manda (`fsm_motores()`), la task frena
  los motores. Lo hace con el mismo mutex que el arbitro, asi un comando que
  llega justo en ese momento ya ve el estado nuevo.
- Si se pierde el joystick o MQTT, se frena solo si era el que manejaba. El
  otro puede seguir.

**Joystick.** Cada boton manda su orden al apretarlo (flanco). Si se
aprietan varios juntos, la parada va primero. La luz muestra el estado y el
joystick vibra en cada cambio:

| Boton    | Orden          |
|----------|----------------|
| X        | `ORDEN_RC`     |
| O        | `ORDEN_IDLE`   |
| PS       | `ORDEN_ESTOP`  |
| Triangulo| `ORDEN_AUTO`   |
| OPTIONS  | `ORDEN_RESET`  |

| Estado          | Luz      |
|-----------------|----------|
| `INIT`          | blanca   |
| `IDLE`          | azul     |
| `RC`            | verde    |
| `AUTO`          | violeta  |
| `ERROR`, `SAFE` | roja     |

## Modo autonomo

Para la FSM, `AUTO` es un estado donde manda el navegador. La FSM decide
cuando se entra (`puede_auto`) y cuando se sale (orden, override, bateria
baja, falla). Todo lo demas es del navegador: `nav_logic.c` (logica pura,
con tests en la PC) y `nav_task.c` (el adaptador).

La mision: arrancar desde cualquier lugar del lago, encontrar la isla y dar
la mayor cantidad posible de vueltas antihorarias a su alrededor, con la
isla a la izquierda, sin chocarla. No termina sola: sigue hasta que el
operador la corta o la bateria baja la pasa a `RC`. No vuelve a ninguna
base.

### Que mide

- **Rumbo**: el de la IMU (giroscopo integrado), acumulado sin envolver. Es
  relativo al arranque: el navegador no necesita el norte.
- **Recorrido**: de las RPM de los dos motores (encoder; si no hay, la
  estimada con la curva) con `NAV_RPM_POR_MPS`. Tiene error de escala, y el
  navegador esta hecho para tolerarlo.
- **Sonar izquierdo** (`FSM_SONAR_IZQ`) y **delantero** (`FSM_SONAR_FRENTE`).
  Cada uno mide cada 120 ms (se turnan de a 60 ms); el navegador usa solo
  las mediciones nuevas para contar, no la ultima repetida. El sonar 3 no se
  usa (`SONAR_3_ENABLED` en 0).

### Fases

| Fase            | Que hace                                                        |
|-----------------|-----------------------------------------------------------------|
| `giro_busqueda` | Gira una vuelta en el lugar y anota lo mas cercano adelante.    |
| `apuntar`       | Se orienta hacia eso (si no vio nada, sigue derecho).           |
| `avanzar`       | Va hacia alla en zigzag (el sonar no ve una pared muy oblicua) hasta tener algo a la izquierda o adelante. |
| `alinear`       | Gira a estribor hasta dejar el objeto a la izquierda.           |
| `seguir`        | Lo sigue a 0.7 m. Prueba de curvatura: si en 3 m el rumbo sube mas de 10 grados, gira alrededor de algo: es la isla. |
| `localizar`     | Es la pared. Un filtro de Bayes compara el giro del rumbo con la firma de la pared hasta saber en que parte del borde esta. |
| `cruzar_giro`, `cruzar` | En el centro de una zona de cruce (donde la isla queda cerca y de frente), gira 90 grados a estribor y va derecho hacia la isla. |
| `vueltas`       | Sigue la isla y cuenta las vueltas con el rumbo acumulado (2 pi por vuelta). |

Tambien en `seguir` se consulta el filtro: si ya sabe donde esta y lo medido
encaja con la firma de la pared, cruza sin esperar la prueba de curvatura.

En `vueltas` se verifica todo el tiempo que siga siendo la isla: alrededor
de ella, 8 m de recorrido son unos 115 grados de giro; siguiendo una pared,
nada o negativo. Si en los ultimos 8 m giro menos de 60 grados, no es la
isla (era la pared, o siguio a un barco): vuelve a `localizar`. Las vueltas
completas ya contadas se conservan.

Siguiendo algo, si aparece un obstaculo adelante (a menos de 1 m) esquiva a
estribor, y si esta a menos de 0.5 m deja de avanzar. Si pierde lo que
seguia a la izquierda, gira hacia ese lado a buscarlo; si en 8 s no lo
encuentra, vuelve a `giro_busqueda`.

### La firma de la pared

`esp32/include/mapa_ref.h` la genera `scripts/gen_mapa.py` a partir de
`Lago.dxf` (en metros):

```bash
python scripts/gen_mapa.py            # escribe esp32/include/mapa_ref.h
python scripts/gen_mapa.py --figura   # y una figura para revisarla
```

Es la trayectoria que hace el barco siguiendo la pared a 0.7 m, cada 10 cm:
el giro del rumbo en los ultimos 2 m en cada punto (`MAPA_DPSI`) y donde
conviene cruzar hacia la isla (`MAPA_CRUCE`, con la distancia en
`MAPA_D_CRUCE`). Si cambia el mapa, hay que volver a generarla.

### Fallas

El navegador avisa `AUTO_FALLA` (y frena) si:

| Falla          | Cuando                                                          |
|----------------|-----------------------------------------------------------------|
| `sin_hallazgo` | `NAV_FALLA_BUSQUEDA_S` (120 s) buscando sin enganchar nada a la izquierda. |
| `bloqueado`    | algo adelante a menos de `NAV_BLOQUEO_M` (0.5 m) por mas de `NAV_BLOQUEO_S` (10 s). |
| `busquedas`    | `NAV_FALLA_N_BUSQUEDAS` (3) busquedas seguidas que terminan sin llegar a seguir algo. |

### Motores

El navegador pide velocidad (m/s) y velocidad de giro (rad/s);
`nav_ctrl_rpm()` las pasa a RPM de cada motor (A = izquierdo, B = derecho):

- avance en lazo abierto: `v * NAV_RPM_POR_MPS` en los dos;
- giro con el giroscopo: diferencia B - A = feedforward
  (`w * NAV_RPM_POR_RADPS`) mas un PI sobre el error de velocidad de giro
  (`NAV_KP_GIRO`, `NAV_KI_GIRO`, integrador hasta `NAV_I_GIRO_MAX`);
- si un motor pasa `NAV_RPM_MAX`, se escalan los dos (se conserva el giro).

Las RPM van por `fsm_task_motor()` con origen `NAVEGADOR`, cada 50 ms.

Una RPM no nula por debajo del minimo de la curva (50) se sube al minimo,
asi que los giros muy suaves salen a saltos. El PI de giro lo compensa en
promedio.

### Calibracion

`NAV_RPM_POR_MPS` y `NAV_RPM_POR_RADPS` son **provisorias**: hay que medirlas
en el agua con `scripts/calibrar_nav.py`, en `RC`:

```bash
# Proa a una pared a 3 m o mas; el sonar delantero mide cuanto se acerca.
python scripts/calibrar_nav.py avance --rpm 70 90 110
# En aguas libres; la IMU mide la velocidad de giro.
python scripts/calibrar_nav.py giro --base 90 --dif 20 40 60
```

Cada uno graba en `datos/` y al final escribe el `#define` para `config.h`.
Un CSV grabado se vuelve a analizar con `analizar <csv>`.

### Validacion

El navegador se valido en un simulador del lago (fuera del repo) con el
mismo `nav_logic.c`, la temporizacion de los sonares del firmware, sonares
con cono, fallas, ecos espurios y rebote en paredes oblicuas, error de
escala en la odometria y deriva. En 40 corridas de 10 minutos desde puntos
al azar:

| Escenario   | Llega a la isla | Mediana | Choques | Vueltas (media) |
|-------------|-----------------|---------|---------|-----------------|
| normal      | 39/40           | 127 s   | 0       | 5.1             |
| intermedio (mas fallas, odometria +-20 %) | 39/40 | 150 s | 0 | 3.8     |
| odometria +-40 %                          | 37/40 | 223 s | 2 | 3.3     |
| adverso (sonar que no ve mas alla de 30 grados de incidencia, deriva fuerte) | 24/40 | 201 s | 19 | 1.6 |

Con 3 barcos que se mueven al azar (escenario normal) llega a la isla en
39/40, pero las vueltas bajan a 2.2 de media: cuando un barco se cruza entre
el barco y la isla, el navegador lo sigue, lo descarta y vuelve a
`localizar`, y ahi deja de contar vueltas hasta encontrar la isla de nuevo.

### Que publica

`barco/nav/estado` cada `NAV_PUBLICAR_MS` mientras esta en `AUTO` (formato en
`COMMS.md`). Cada cambio de fase se loguea con `ESP_LOGI`.

### Constantes en `config.h`

| Constante                | Que es                                          |
|--------------------------|-------------------------------------------------|
| `NAV_PERIOD_MS`          | periodo del navegador (50 ms)                   |
| `NAV_PUBLICAR_MS`        | periodo de `barco/nav/estado`                   |
| `NAV_V_CRUCERO`          | velocidad siguiendo la pared o la isla (0.3 m/s) |
| `NAV_FALLA_*`, `NAV_BLOQUEO_*` | fallas del navegador                      |
| `NAV_RPM_POR_MPS`        | RPM por m/s de avance (provisoria)              |
| `NAV_RPM_POR_RADPS`      | diferencia de RPM por rad/s de giro (provisoria) |
| `NAV_KP_GIRO`, `NAV_KI_GIRO`, `NAV_I_GIRO_MAX` | PI de giro                |
| `NAV_RPM_MAX`            | tope de RPM de cada motor                       |

## Registro de transiciones

Cada transicion:

- se loguea con `ESP_LOGI`;
- se publica en `barco/fsm/evento` como `{t_ms, desde, hacia, evento, origen, causa}`;
- se guarda en un buffer circular con las ultimas `FSM_LOG_TRANSICIONES`
  (16). `{"orden":"registro"}` en `barco/fsm/cmd` lo publica entero en
  `barco/fsm/registro`, para reconstruir un incidente. Cuando se
  llena, se pisa la mas vieja; un contador cuenta todas las transiciones
  desde el arranque, para saber cuantas se perdieron.

Cada registro tiene `{t_ms, desde, hacia, evento, origen, causa}`.

El estado actual se publica retenido en `barco/fsm/estado`.

## Implementacion

- **`fsm_logic.c`**: C puro, sin ESP-IDF, con tests en la PC
  (`tests/test_fsm_logic.c`). Recibe un evento y las entradas, devuelve el
  estado nuevo y las salidas. No bloquea nunca.
- **La tabla de transiciones** es un arreglo `static const` de filas
  `{desde, evento, guarda, hacia, causa}`, donde `desde` es una
  mascara de estados. En el ESP32 queda en flash, no en RAM. La busqueda es
  lineal: con ~20 filas a 50 Hz no se nota. Un test verifica que no haya dos
  filas para el mismo estado y evento.
- **Las acciones** de la columna "Accion" son acciones de entrada al estado
  nuevo y las ejecuta la task al ver la transicion. La tabla solo guarda la
  causa al entrar a `ERROR` o `SAFE`.
- **`fsm_procesar()`** recibe todos los eventos de un tick, los aplica con
  la prioridad de arriba y devuelve la transicion que hubo (si hubo), para
  que la task la registre y la publique. `fsm_registro_*` es el buffer circular.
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
