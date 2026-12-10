// Parametros de ajuste del control de motores.
#pragma once

// PWM sobre ENA/ENB (LEDC). 20 kHz queda fuera del rango audible.
#define PWM_FREQ_HZ            20000
#define PWM_RESOLUTION_BITS    10

// +1 / -1: invertir si con comando positivo el motor empuja hacia atras.
#define MOTOR_A_SIGN           (+1)
#define MOTOR_B_SIGN           (+1)

// Limite de duty aplicado al driver (%).
#define MOTOR_MAX_DUTY_PCT     100.0f

// Periodo de la task de control.
#define CONTROL_PERIOD_MS      10

// Rampas de aceleracion / desaceleracion.
#define RAMP_RPM_PER_S         200.0f
#define RAMP_DUTY_PER_S        150.0f

// Tiempo minimo detenido antes de invertir el sentido de giro.
#define REVERSE_HOLD_MS        200

// Sin comando nuevo durante este tiempo, el motor se detiene.
#define CMD_TIMEOUT_MS         1000

// ---- Red ----

// Reconexion del WiFi y del broker: la espera arranca en el minimo y se
// duplica en cada intento fallido, hasta el maximo (+-25 % al azar).
#define WIFI_BACKOFF_MIN_MS    500
#define WIFI_BACKOFF_MAX_MS    10000
#define MQTT_BACKOFF_MIN_MS    1000
#define MQTT_BACKOFF_MAX_MS    10000

// Keepalive con el broker (s). Si no sabe nada del barco en 1.5 veces esto,
// publica el last will en barco/conexion. El cliente manda un ping cada la
// mitad.
#define MQTT_KEEPALIVE_S       5

// Periodo de publicacion del estado por MQTT.
#define STATE_PERIOD_MS        100

// Telemetria completa (barco/telemetria): todo el barco en un mensaje.
#define TELEM_PERIOD_MS        100     // 10 Hz

// ---- Lazo de velocidad (PI con la curva como feedforward, speed_ctrl.h) ----
// 1 = arranca pidiendo el lazo cerrado (solo actua en modo rpm, y solo con los
// dos encoders sanos). Con ENC_x_SIGN al reves, el PI empuja para el lado
// equivocado y satura: volver a 0 si se cambia un encoder o un motor.
// Probado el 2026-12-09: signos, lazo en el agua y falla de encoder.
#define MOTOR_CLOSED_LOOP      1
// Identificacion del 2026-12-09 en el agua, amarrado (escalones de duty
// 70 -> 85 %, datos/escalon_20261209_172838.csv):
//   motor A: K = 5.37 RPM/%, tau = 87 ms, retardo 40 ms
//   motor B: K = 5.47 RPM/%, tau = 72 ms, retardo 40 ms
// Ganancias con lambda = tau, el juego mas conservador de los dos motores.
// Verificadas con el lazo cerrado (datos/lazo_20261209_173554.csv y
// lazo_20261209_173810.csv, 70-140 rpm): error medio ~0, sin saturar; el
// "sobrepico" que informa el script es el ripple propio del motor (+-4-5 rpm,
// igual que en lazo abierto), no un sobrepaso del lazo.
#define SPEED_KP               0.118f   // % de duty por RPM de error
#define SPEED_KI               1.465f   // % de duty por RPM y por segundo
// Cuanto se puede apartar el integrador de la curva (% de duty).
#define SPEED_I_MAX_PCT        25.0f
// Constante de tiempo del modelo de referencia: la tau del motor. Evita que
// el PI integre el retraso normal del motor y se pase al terminar la rampa.
// 0 = sin modelo.
#define SPEED_REF_TAU_MS       80.0f
// El lazo se cierra cuando los dos encoders llevan este tiempo sanos (al
// arrancar y despues de cada falla). Si algo falla, se abre enseguida.
#define SPEED_REENTER_MS       500

// ---- Encoders AS5600 (uno por motor, en el eje de salida) ----
// Motor A en el bus I2C 0 (con la IMU), motor B en el bus 1. Por ahora solo
// miden: el control sigue en lazo abierto.

// 1 = conectado. Con 0 no se lo lee y la telemetria lo marca deshabilitado.
#define ENC_A_ENABLED          1
#define ENC_B_ENABLED          1

// +1 / -1: invertir si con comando positivo la rpm medida sale negativa.
#define ENC_A_SIGN             (+1)
#define ENC_B_SIGN             (-1)

// Los dos a 100 kHz: el bus 0 no da mas (pull-ups del GY-521) y asi los dos
// encoders se comportan igual. Una lectura tarda ~0.5 ms.
#define ENC_I2C_HZ             100000
// Corto, para que un bus trabado no frene la task de control (10 ms).
#define ENC_I2C_TIMEOUT_MS     3

// Velocidad: diferencia de posicion contra la de hace N lecturas (a 100 Hz,
// 2 = 20 ms; una cuenta en 20 ms son ~0.7 RPM) y pasabajos de primer orden.
#define ENC_WINDOW_SAMPLES     2
#define ENC_FILTER_TAU_MS      20.0f

// Lecturas fallidas seguidas para dar el encoder por caido.
#define ENC_FAIL_LIMIT         5
// Caido, se lo vuelve a probar cada tanto (no en cada ciclo de control).
#define ENC_RETRY_MS           1000
// Cada cuanto se lee el estado del iman (registros STATUS y AGC).
#define ENC_STATUS_PERIOD_MS   500

// Motor trabado: duty >= ENC_STALL_DUTY_PCT y menos de ENC_STALL_RPM durante
// ENC_STALL_MS. El duty tiene que estar por encima de la zona muerta (el
// primer punto de motor_calibration.h): si no, quieto es lo normal.
#define ENC_STALL_DUTY_PCT     85.0f
#define ENC_STALL_RPM          5.0f
#define ENC_STALL_MS           500

// Log por el monitor serie del angulo y la velocidad de cada encoder, para
// la prueba en banco. 0 = apagado.
#define ENC_DIAG_LOG_MS        500

// ---- Sonares HC-SR04 ----

// 1 = conectado.
#define SONAR_1_ENABLED        1
#define SONAR_2_ENABLED        1
#define SONAR_3_ENABLED        0

// Calibracion de cada sensor: mm = medido * SCALE + OFFSET_MM, aplicada a
// cada medicion valida. Los dos valores salen de
// scripts/sonar_stats.py --ajuste (recta por varias distancias). Con una sola
// distancia, dejar SCALE en 1 y poner en OFFSET_MM el error con el signo
// cambiado (si marca 10 mm de mas, -10).
#define SONAR_1_SCALE          1.0271f
#define SONAR_2_SCALE          1.0197f
#define SONAR_3_SCALE          1.000f
#define SONAR_1_OFFSET_MM      4
#define SONAR_2_OFFSET_MM      1
#define SONAR_3_OFFSET_MM      0



// Se mide un sensor por turno, para que no escuchen el eco de otro.
#define SONAR_SLOT_MS          60
// Espera maxima del eco dentro del turno (menor que SONAR_SLOT_MS).
#define SONAR_ECHO_TIMEOUT_MS  40

// Rango util del sensor.
#define SONAR_MIN_MM           20
#define SONAR_MAX_MM           4000

// ---- Bateria (2S 18650, divisor resistivo en GPIO35) ----

// Divisor: + del pack -> R_TOP -> GPIO35 -> R_BOTTOM -> GND.
#define BAT_R_TOP_OHM          39000.0f
#define BAT_R_BOTTOM_OHM       10000.0f
// Ajuste fino: (tension medida con el multimetro) / (tension que informa el
// ESP32). Corrige la tolerancia de las resistencias y del ADC.
// Medido con fuente de 7.00 V: el ESP32 marcaba 7.16 V.
#define BAT_CAL_FACTOR         0.978f

#define BAT_CELLS              2

// Umbrales del pack (2S): 3.5 V y 3.3 V por celda.
#define BAT_LOW_V              7.0f
#define BAT_CRITICAL_V         6.6f
// Para volver a un nivel mejor hay que superar el umbral por esto.
#define BAT_HYST_V             0.15f
// Debajo de esto no hay bateria: el ESP32 esta por USB. Con el pack por
// debajo de ~5.5 V el buck ya no alimenta al ESP32, y con el interruptor
// apagado el divisor lee ~4.9 V (los 5 V del USB vuelven por el buck).
#define BAT_ABSENT_V           5.5f

// Una medicion cada BAT_SAMPLE_MS, promediando BAT_OVERSAMPLE lecturas del ADC.
#define BAT_SAMPLE_MS          100
#define BAT_OVERSAMPLE         16
// Filtro exponencial: con 0.1 y 100 ms tarda ~1 s en seguir un cambio.
#define BAT_FILTER_ALPHA       0.1f
// Un nivel nuevo tiene que sostenerse este tiempo: el arranque de un motor
// baja la tension ~150 ms.
#define BAT_HOLD_MS            3000
#define BAT_PUBLISH_MS         1000

// ---- IMU MPU-6050 (I2C en GPIO21/22) ----

// Montaje: que flecha del modulo apunta a la proa y cual hacia arriba. 
// Tienen que ser ejes distintos. Al arrancar, si la gravedad no cae 
// sobre IMU_UP el monitor avisa.
#define IMU_FORWARD            IMU_AXIS_X_POS
#define IMU_UP                 IMU_AXIS_Z_POS

// 100 kHz: los pull-ups de 4.7k del GY-521 no alcanzan para 400 kHz.
#define IMU_I2C_HZ             100000
#define IMU_SAMPLE_MS          10      // 100 Hz

// Calibracion del giroscopio al arrancar, con el barco quieto: promedia
// IMU_CAL_SAMPLES lecturas. Si en ese tiempo algun eje varia mas de
// IMU_CAL_MAX_RANGE_DPS, se movio y se repite.
#define IMU_CAL_SAMPLES        100
#define IMU_CAL_MAX_RANGE_DPS  2.0f

// Filtro exponencial de roll y pitch (el acelerometro ve la vibracion).
#define IMU_TILT_ALPHA         0.1f

// Lecturas fallidas seguidas antes de reiniciar el bus y el sensor.
#define IMU_MAX_FAILS          3
#define IMU_PUBLISH_MS         50      // 20 Hz

// ---- Joystick de PS4 (Bluetooth, Bluepad32) ----

// 0 = sin joystick: no se levanta el Bluetooth y el WiFi anda sin power save
// (sin la radio compartida con el BT). Para los ensayos por MQTT, si el WiFi
// se corta. El codigo de Bluepad32 se compila igual (lo pide sdkconfig).
#define JOY_ENABLED            0

// Duty con el que arranca el motor y duty con el stick a fondo. 
// El recorrido del stick se reparte entre los dos.
#define JOY_DUTY_MIN           50.0f
#define JOY_DUTY_MAX           100.0f

// Zona muerta de cada eje (fraccion del recorrido): los sticks no vuelven
// exactamente a cero.
#define JOY_DEADZONE           0.10f
// Despues de mezclar, un motor con menos de esto queda parado.
#define JOY_MIX_EPS            0.05f

// 0 = arcade (stick izq. adelante/atras, stick der. gira).
// 1 = tanque (stick izq. motor A, stick der. motor B).
#define JOY_MODE_TANK          0

// 1 = intercambiar motores A y B, si el barco gira al reves.
#define JOY_SWAP_MOTORS        0

// Periodo minimo entre comandos (el joystick reporta mucho mas rapido).
#define JOY_SEND_PERIOD_MS     20

// 1 = imprime en el monitor lo que llega del joystick y el duty que se manda
// (dos veces por segundo)..
#define JOY_DEBUG_LOG          1

// ---- Maquina de estados (FSM.md) ----

// Periodo de la task de la FSM (50 Hz).
#define FSM_PERIOD_MS          20

// Transiciones que se guardan para reconstruir un incidente (las ultimas).
#define FSM_LOG_TRANSICIONES   16

// Ordenes (joystick, MQTT) que pueden esperar entre dos ticks.
#define FSM_COLA_ORDENES       8

// Un stick que pasa esto (fraccion del recorrido) en AUTO le devuelve el
// mando al operador. Mas que la zona muerta, para que un roce no lo saque.
#define FSM_OVERRIDE_UMBRAL    0.5f

// Edad maxima de los datos para considerar vivo un sensor. La IMU lee a
// 100 Hz; los sonares se turnan, uno cada SONAR_SLOT_MS.
#define FSM_IMU_EDAD_MAX_MS    200
#define FSM_SONAR_EDAD_MAX_MS  500

// Que sonar (1..3, como en PINMAP.md) mira a la izquierda y cual adelante.
#define FSM_SONAR_IZQ          1
#define FSM_SONAR_FRENTE       2

// Tiempo maximo del autotest al arrancar. Termina antes si todo da bien; si
// no, espera esto para darle tiempo a los reintentos (la IMU tarda ~1 s en
// calibrar el giroscopo).
#define FSM_AUTOTEST_MS        3000

// ---- Navegador del modo autonomo ("Modo autonomo" en FSM.md) ----

// Periodo del navegador (20 Hz) y de barco/nav/estado.
#define NAV_PERIOD_MS          50
#define NAV_PUBLICAR_MS        200

// Velocidad de crucero siguiendo la pared o la isla (m/s). Las ganancias del
// navegador se validaron en el simulador con 0.3.
#define NAV_V_CRUCERO          0.3f

// Fallas del navegador (FSM_EV_AUTO_FALLA).
#define NAV_FALLA_BUSQUEDA_S   120.0f  // buscando sin enganchar nada
#define NAV_BLOQUEO_M          0.5f    // algo adelante mas cerca que esto...
#define NAV_BLOQUEO_S          10.0f   // ... durante mas que esto
#define NAV_FALLA_N_BUSQUEDAS  3       // busquedas seguidas sin exito

// De velocidad y giro a RPM (nav_ctrl_rpm). PROVISORIOS: medirlos con
// scripts/calibrar_nav.py (ver "Calibracion" en FSM.md).
//   NAV_RPM_POR_MPS    RPM de los dos motores por m/s de avance.
//   NAV_RPM_POR_RADPS  diferencia de RPM (B - A) por rad/s de giro.
#define NAV_RPM_POR_MPS        300.0f
#define NAV_RPM_POR_RADPS      60.0f
// PI sobre el error de velocidad de giro (giroscopo), en RPM de diferencia.
#define NAV_KP_GIRO            30.0f   // RPM por rad/s
#define NAV_KI_GIRO            30.0f   // RPM por rad
#define NAV_I_GIRO_MAX         60.0f
// Tope de RPM de cada motor (la curva llega a ~128).
#define NAV_RPM_MAX            120.0f

