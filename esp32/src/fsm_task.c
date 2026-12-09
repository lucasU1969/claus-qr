#include "fsm_task.h"
#include "fsm_logic.h"
#include "estado_barco.h"
#include "joystick.h"
#include "mqtt_link.h"
#include "motor_task.h"
#include "config.h"

#include <stdio.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#define FSM_TASK_PRIO    7      // debajo del control de motores (10), arriba
                                // de los sonares (6) y de MQTT (5)
#define FSM_STACK_BYTES  4096

// Lo que se procesa en un tick: autotest, ordenes, flancos y TICK.
#define MAX_EVENTOS_TICK  (1 + FSM_COLA_ORDENES + FSM_MAX_FLANCOS + 1)

static const char *TAG = "fsm";

static QueueHandle_t  s_ordenes;
static portMUX_TYPE   s_lock = portMUX_INITIALIZER_UNLOCKED;
static fsm_t          s_pub;          // copia para fsm_task_get

// El arbitro y el estado que usa. Un mutex (no un spinlock) porque adentro
// se llama a motor_task, que bloquea. Cambiar de estado y frenar se hace con
// el mutex tomado: asi un comando que llega justo en ese momento ve el estado
// nuevo, y no queda un comando viejo andando despues del frenado.
static SemaphoreHandle_t s_arb_lock;
static fsm_arbitro_t     s_arb;
static fsm_estado_t      s_arb_estado;

// Solo los usa la task.
static fsm_t          s_fsm;
static fsm_registro_t s_registro;
static bool           s_estado_pendiente;   // falta publicar barco/fsm/estado
static volatile bool  s_registro_pedido;    // lo escribe el handler de MQTT

// El mismo reloj que los sensores (estado_barco), para comparar tiempos.
static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static bool fresco(bool valido, uint32_t edad_ms, uint32_t max_ms)
{
    return valido && edad_ms <= max_ms;
}

// ---- Entradas, condiciones y autotest a partir de la foto del barco ----

typedef struct {
    estado_barco_t    barco;
    joystick_estado_t joy;
    bool              mqtt;
} foto_t;

static void tomar_foto(foto_t *f)
{
    estado_barco_get(&f->barco);
    joystick_get(&f->joy);
    f->mqtt = mqtt_link_connected();
}

static bool imu_ok(const estado_barco_t *b)
{
    return b->imu.state == IMU_STATE_OK &&
           fresco(b->imu_valid, b->imu_edad_ms, FSM_IMU_EDAD_MAX_MS);
}

static bool sonar_ok(const estado_barco_t *b, int id)
{
    const estado_sonar_t *s = &b->sonar[id - 1];
    return fresco(s->valid, s->edad_ms, FSM_SONAR_EDAD_MAX_MS);
}

static bat_level_t bat_nivel(const estado_barco_t *b)
{
    // Sin ninguna lectura todavia, como si no hubiera bateria: puede_auto
    // queda bloqueado y no se dispara ningun flanco.
    return b->bat.valid ? b->bat.level : BAT_ABSENT;
}

static fsm_entradas_t armar_entradas(const foto_t *f)
{
    return (fsm_entradas_t){
        .joy_conectado   = f->joy.conectado,
        .joy_en_reposo   = f->joy.conectado && f->joy.stick_max <= JOY_DEADZONE,
        .mqtt_conectado  = f->mqtt,
        .imu_ok          = imu_ok(&f->barco),
        .sonar_izq_ok    = sonar_ok(&f->barco, FSM_SONAR_IZQ),
        .sonar_frente_ok = sonar_ok(&f->barco, FSM_SONAR_FRENTE),
        .bat             = bat_nivel(&f->barco),
    };
}

static fsm_condiciones_t armar_condiciones(const fsm_entradas_t *in,
                                           const foto_t *f)
{
    return (fsm_condiciones_t){
        .enlace        = in->joy_conectado || in->mqtt_conectado,
        .sensores_auto = in->imu_ok && in->sonar_izq_ok && in->sonar_frente_ok,
        .bat           = in->bat,
        .stick_fuera   = f->joy.conectado &&
                         f->joy.stick_max > FSM_OVERRIDE_UMBRAL,
    };
}

static fsm_chq_res_t chq_encoder(encoder_state_t st)
{
    switch (st) {
    case ENC_ST_OK:
    case ENC_ST_DISABLED: return FSM_CHQ_OK;       // deshabilitado a proposito
    case ENC_ST_INIT:     return FSM_CHQ_PENDIENTE;
    default:              return FSM_CHQ_FALLA;
    }
}

static fsm_chq_res_t chq_imu(const estado_barco_t *b)
{
    if (imu_ok(b)) return FSM_CHQ_OK;
    if (b->imu.state == IMU_STATE_INIT || b->imu.state == IMU_STATE_CALIBRATING) {
        return FSM_CHQ_PENDIENTE;
    }
    return FSM_CHQ_FALLA;
}

static fsm_chq_res_t chq_sonar(const estado_barco_t *b, int id)
{
    const estado_sonar_t *s = &b->sonar[id - 1];
    if (!s->enabled) return FSM_CHQ_FALLA;          // AUTO lo necesita
    if (!s->valid) return FSM_CHQ_PENDIENTE;
    return sonar_ok(b, id) ? FSM_CHQ_OK : FSM_CHQ_FALLA;
}

static void chequear(const estado_barco_t *b, fsm_chq_res_t r[FSM_N_CHEQUEOS])
{
    r[FSM_CHQ_BATERIA]      = b->bat.valid ? FSM_CHQ_OK : FSM_CHQ_PENDIENTE;
    r[FSM_CHQ_ENCODER_A]    = chq_encoder(b->motor[0].enc.state);
    r[FSM_CHQ_ENCODER_B]    = chq_encoder(b->motor[1].enc.state);
    r[FSM_CHQ_IMU]          = chq_imu(b);
    r[FSM_CHQ_SONAR_IZQ]    = chq_sonar(b, FSM_SONAR_IZQ);
    r[FSM_CHQ_SONAR_FRENTE] = chq_sonar(b, FSM_SONAR_FRENTE);
}

static void informar_autotest(const fsm_chq_res_t r[FSM_N_CHEQUEOS],
                              fsm_autotest_t res)
{
    for (int c = 0; c < FSM_N_CHEQUEOS; c++) {
        if (r[c] == FSM_CHQ_OK) continue;
        const bool crit = fsm_chequeo_critico((fsm_chequeo_t)c);
        const char *que = r[c] == FSM_CHQ_FALLA ? "falla" : "sin datos";
        if (crit) {
            ESP_LOGE(TAG, "autotest: %s %s (critico)",
                     fsm_chequeo_name((fsm_chequeo_t)c), que);
        } else {
            const bool enc = c == FSM_CHQ_ENCODER_A || c == FSM_CHQ_ENCODER_B;
            ESP_LOGW(TAG, "autotest: %s %s (%s)",
                     fsm_chequeo_name((fsm_chequeo_t)c), que,
                     enc ? "lazo abierto" : "AUTO bloqueado");
        }
    }
    ESP_LOGI(TAG, "autotest: %s", res == FSM_AUTOTEST_OK ? "ok" : "FALLA");
}

// ---- Publicaciones ----

static void publicar_estado(uint32_t t)
{
    char msg[160];
    int n = snprintf(msg, sizeof msg,
        "{\"estado\":\"%s\",\"causa\":\"%s\",\"volver\":%s,"
        "\"desde_ms\":%lu,\"t_ms\":%lu}",
        fsm_estado_name(s_fsm.estado), fsm_causa_name(s_fsm.causa),
        s_fsm.volver ? "true" : "false",
        (unsigned long)s_fsm.desde_ms, (unsigned long)t);
    if (n <= 0 || n >= (int)sizeof msg) return;
    // Si no hay broker queda pendiente y se manda al reconectar: el retenido
    // tiene que ser siempre el ultimo estado.
    s_estado_pendiente = !mqtt_link_publish_retained(TOPIC_FSM_ESTADO, msg, n);
}

// Escribe una transicion en JSON. n: numero de transicion desde el
// arranque (un salto = perdidas). Devuelve lo mismo que snprintf.
static int transicion_json(char *dst, size_t size, const fsm_transicion_t *tr,
                           uint32_t n)
{
    return snprintf(dst, size,
        "{\"n\":%lu,\"t_ms\":%lu,\"desde\":\"%s\",\"hacia\":\"%s\","
        "\"evento\":\"%s\",\"origen\":\"%s\",\"causa\":\"%s\","
        "\"accion\":\"%s\"}",
        (unsigned long)n, (unsigned long)tr->t_ms,
        fsm_estado_name(tr->desde), fsm_estado_name(tr->hacia),
        fsm_ev_name(tr->evento), fsm_origen_name(tr->origen),
        fsm_causa_name(tr->causa),
        tr->accion == FSM_ACC_VOLVER ? "volver" : "ninguna");
}

static void registrar(const fsm_transicion_t *tr)
{
    fsm_registro_agregar(&s_registro, tr);

    const char *accion = tr->accion == FSM_ACC_VOLVER ? " (pide volver)" : "";
    ESP_LOGI(TAG, "%s -> %s por %s (%s) causa=%s%s",
             fsm_estado_name(tr->desde), fsm_estado_name(tr->hacia),
             fsm_ev_name(tr->evento), fsm_origen_name(tr->origen),
             fsm_causa_name(tr->causa), accion);

    char msg[200];
    int n = transicion_json(msg, sizeof msg, tr, s_registro.total);
    if (n > 0 && n < (int)sizeof msg) {
        mqtt_link_publish(TOPIC_FSM_EVENTO, msg, n);
    }
}

// Todo el registro en un mensaje, de la mas vieja a la mas nueva. Estatico:
// no entra en el stack de la task.
static char s_msg_registro[64 + FSM_LOG_TRANSICIONES * 200];

static void publicar_registro(uint32_t t)
{
    char *p = s_msg_registro;
    const char *fin = s_msg_registro + sizeof s_msg_registro;
    int n = snprintf(p, (size_t)(fin - p), "{\"t_ms\":%lu,\"total\":%lu,"
                     "\"transiciones\":[", (unsigned long)t,
                     (unsigned long)s_registro.total);
    if (n <= 0 || n >= fin - p) return;
    p += n;
    // La mas vieja que queda es la numero total - n + 1.
    const uint32_t primera = s_registro.total - s_registro.n + 1;
    for (unsigned i = 0; i < s_registro.n; i++) {
        n = transicion_json(p, (size_t)(fin - p),
                            fsm_registro_leer(&s_registro, i), primera + i);
        if (n <= 0 || n >= fin - p) return;
        p += n;
        if (i + 1 < s_registro.n) {
            if (fin - p < 2) return;
            *p++ = ',';
        }
    }
    if (fin - p < 3) return;
    *p++ = ']';
    *p++ = '}';
    mqtt_link_publish(TOPIC_FSM_REGISTRO, s_msg_registro,
                      (int)(p - s_msg_registro));
}

// Una orden que no produjo ninguna transicion: se avisa, porque el operador
// espera que pase algo.
static void avisar_ignoradas(const fsm_evento_t *evs, unsigned n_evs,
                             const fsm_transicion_t *out, unsigned n_out,
                             fsm_estado_t estado_antes)
{
    for (unsigned i = 0; i < n_evs; i++) {
        if (evs[i].origen == FSM_ORIGEN_INTERNO ||
            evs[i].tipo == FSM_EV_OVERRIDE) {
            continue;
        }
        bool aplicada = false;
        for (unsigned k = 0; k < n_out; k++) {
            if (out[k].evento == evs[i].tipo &&
                out[k].origen == evs[i].origen) {
                aplicada = true;
            }
        }
        if (!aplicada) {
            ESP_LOGW(TAG, "%s (%s) ignorada en %s", fsm_ev_name(evs[i].tipo),
                     fsm_origen_name(evs[i].origen),
                     fsm_estado_name(estado_antes));
        }
    }
}

// ---- La task ----

static void fsm_task(void *arg)
{
    (void)arg;
    const uint32_t t0 = now_ms();
    bool autotest_hecho = false;

    foto_t foto;
    tomar_foto(&foto);
    fsm_entradas_t in = armar_entradas(&foto);
    fsm_condiciones_t antes = armar_condiciones(&in, &foto);

    TickType_t last = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(FSM_PERIOD_MS));
        const uint32_t t = now_ms();

        tomar_foto(&foto);
        in = armar_entradas(&foto);
        const fsm_condiciones_t ahora = armar_condiciones(&in, &foto);

        fsm_evento_t evs[MAX_EVENTOS_TICK];
        unsigned n = 0;

        if (!autotest_hecho) {
            fsm_chq_res_t r[FSM_N_CHEQUEOS];
            chequear(&foto.barco, r);
            fsm_autotest_t res = fsm_autotest(r, t - t0);
            if (res != FSM_AUTOTEST_PENDIENTE) {
                autotest_hecho = true;
                informar_autotest(r, res);
                // Si mientras tanto hubo una parada de emergencia, ya no
                // esta en INIT: una falla critica igual tiene que trabarlo.
                fsm_ev_t ev = FSM_EV_AUTOTEST_OK;
                if (res == FSM_AUTOTEST_FALLA) {
                    ev = s_fsm.estado == FSM_INIT ? FSM_EV_AUTOTEST_FALLA
                                                  : FSM_EV_FALLA_SISTEMA;
                }
                evs[n++] = (fsm_evento_t){ ev, FSM_ORIGEN_INTERNO };
            }
        }

        fsm_evento_t orden;
        while (n < 1 + FSM_COLA_ORDENES &&
               xQueueReceive(s_ordenes, &orden, 0) == pdTRUE) {
            evs[n++] = orden;
        }

        n += fsm_flancos(&antes, &ahora, &evs[n]);
        antes = ahora;

        evs[n++] = (fsm_evento_t){ FSM_EV_TICK, FSM_ORIGEN_INTERNO };

        const fsm_estado_t estado_antes = s_fsm.estado;
        fsm_transicion_t out[FSM_MAX_TR_TICK];
        unsigned n_out = fsm_procesar(&s_fsm, evs, n, &in, t, out);
        for (unsigned k = 0; k < n_out; k++) registrar(&out[k]);
        avisar_ignoradas(evs, n, out, n_out, estado_antes);

        if (n_out > 0) {
            xSemaphoreTake(s_arb_lock, portMAX_DELAY);
            // Cambio quien manda: frenar lo que estaba andando.
            if (fsm_motores(s_fsm.estado) != fsm_motores(estado_antes)) {
                fsm_arbitro_olvidar(&s_arb);
                motor_task_stop_all();
            }
            s_arb_estado = s_fsm.estado;
            taskENTER_CRITICAL(&s_lock);
            s_pub = s_fsm;
            taskEXIT_CRITICAL(&s_lock);
            xSemaphoreGive(s_arb_lock);
        }
        if (n_out > 0 || (s_estado_pendiente && foto.mqtt)) {
            publicar_estado(t);
        }
        if (s_registro_pedido) {
            s_registro_pedido = false;
            publicar_registro(t);
        }
    }
}

void fsm_task_start(void)
{
    s_ordenes = xQueueCreate(FSM_COLA_ORDENES, sizeof(fsm_evento_t));
    s_arb_lock = xSemaphoreCreateMutex();
    if (!s_ordenes || !s_arb_lock) abort();
    fsm_arbitro_init(&s_arb);

    fsm_init(&s_fsm, now_ms());
    fsm_registro_init(&s_registro);
    s_pub = s_fsm;
    s_arb_estado = s_fsm.estado;
    s_estado_pendiente = true;      // INIT, en cuanto haya broker

    if (xTaskCreate(fsm_task, "fsm", FSM_STACK_BYTES, NULL, FSM_TASK_PRIO,
                    NULL) != pdPASS) {
        abort();
    }
}

bool fsm_task_orden(fsm_ev_t orden, fsm_origen_t origen)
{
    if (!s_ordenes) return false;
    const fsm_evento_t ev = { orden, origen };
    return xQueueSend(s_ordenes, &ev, 0) == pdTRUE;
}

void fsm_task_pedir_registro(void)
{
    s_registro_pedido = true;
}

bool fsm_task_motor(fsm_origen_t origen, const motor_cmd_t *cmd,
                    bool joy_activo)
{
    if (!s_arb_lock) return false;      // la task todavia no arranco
    xSemaphoreTake(s_arb_lock, portMAX_DELAY);
    const fsm_arb_t r = fsm_arbitrar(&s_arb, s_arb_estado, origen, cmd->stop,
                                     joy_activo);
    if (r == FSM_ARB_APLICAR) {
        motor_task_apply(cmd);
    } else if (r == FSM_ARB_FRENAR) {
        motor_task_stop_all();
    }
    xSemaphoreGive(s_arb_lock);
    return r == FSM_ARB_APLICAR;
}

void fsm_task_enlace_perdido(fsm_origen_t origen)
{
    if (!s_arb_lock) return;
    xSemaphoreTake(s_arb_lock, portMAX_DELAY);
    if (fsm_arbitro_enlace_perdido(&s_arb, s_arb_estado, origen) ==
        FSM_ARB_FRENAR) {
        motor_task_stop_all();
        ESP_LOGW(TAG, "se perdio %s, que manejaba -> motores detenidos",
                 fsm_origen_name(origen));
    }
    xSemaphoreGive(s_arb_lock);
}

void fsm_task_get(fsm_t *out)
{
    taskENTER_CRITICAL(&s_lock);
    *out = s_pub;
    taskEXIT_CRITICAL(&s_lock);
}
