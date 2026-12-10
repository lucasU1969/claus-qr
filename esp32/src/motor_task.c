#include "motor_task.h"
#include "motor_driver.h"
#include "motor_calibration.h"
#include "encoders.h"
#include "enc_logic.h"
#include "speed_ctrl.h"
#include "config.h"

#include <math.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"

#define CONTROL_TASK_PRIO    10     // por encima de la task MQTT (5)
#define CONTROL_STACK_BYTES  4096   // I2C de los encoders y sus logs

static const motor_curve_t CURVES[MOTOR_COUNT] = {
    { CURVE_A_POINTS, CURVE_LEN(CURVE_A_POINTS) },
    { CURVE_B_POINTS, CURVE_LEN(CURVE_B_POINTS) },
};

// Ganancias vigentes: arrancan con las de config.h y se cambian por
// motor_task_tune.
static speed_pi_params_t s_params = {
    .kp        = SPEED_KP,
    .ki        = SPEED_KI,
    .i_max     = SPEED_I_MAX_PCT,
    .duty_max  = MOTOR_MAX_DUTY_PCT,
    .tau_ref_s = SPEED_REF_TAU_MS / 1000.0f,
};

// s_lock protege todo lo de abajo.
static SemaphoreHandle_t  s_lock;
static motor_channel_t    s_channels[MOTOR_COUNT];
static motor_output_t     s_outputs[MOTOR_COUNT];   // lazo abierto (la curva)
static float              s_duty[MOTOR_COUNT];      // el que se aplica
static speed_pi_t         s_pi[MOTOR_COUNT];
static speed_loop_state_t s_loop[MOTOR_COUNT];
static enc_stall_t        s_stall[MOTOR_COUNT];
static speed_loop_gate_t  s_gate;                   // uno para los dos motores
static bool               s_loop_requested = MOTOR_CLOSED_LOOP;

// Registro a 100 Hz (buffer circular).
static bool               s_log_on;
static motor_log_sample_t s_log[MOTOR_LOG_LEN];
static uint32_t           s_log_seq;     // seq de la proxima muestra
static int                s_log_head;    // donde va la proxima
static int                s_log_count;   // sin leer

_Static_assert(ENCODER_COUNT == MOTOR_COUNT, "un encoder por motor");

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

// Con s_lock tomado.
static void log_push(uint32_t now, const encoder_status_t enc[])
{
    motor_log_sample_t *s = &s_log[s_log_head];
    s->seq  = s_log_seq++;
    s->t_ms = now;
    for (int i = 0; i < MOTOR_COUNT; i++) {
        s->m[i] = (motor_log_motor_t){
            .target  = s_channels[i].target,
            .rpm_ref = s_outputs[i].rpm_ref,
            .rm      = (float)s_pi[i].dir * s_pi[i].rm,
            .rpm     = enc[i].valid ? enc[i].rpm : NAN,
            .duty    = s_duty[i],
            .ff      = s_outputs[i].duty_pct,
            .i       = s_pi[i].i,
            .loop    = (uint8_t)s_loop[i],
        };
    }
    s_log_head = (s_log_head + 1) % MOTOR_LOG_LEN;
    if (s_log_count < MOTOR_LOG_LEN) s_log_count++;   // si no, piso la mas vieja
}

static void control_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(CONTROL_PERIOD_MS));

        // Fuera del lock: la lectura I2C puede esperar a que la IMU suelte
        // el bus 0, y no tiene que trabar a quien manda comandos.
        encoders_sample();

        xSemaphoreTake(s_lock, portMAX_DELAY);
        uint32_t now = now_ms();

        // Lazo cerrado para los dos motores o para ninguno: los dos encoders
        // tienen que estar sanos (la traba es la del ciclo anterior).
        encoder_status_t enc[MOTOR_COUNT];
        bool enc_ok[MOTOR_COUNT];
        for (int i = 0; i < MOTOR_COUNT; i++) {
            encoders_get(i, &enc[i]);
            enc_ok[i] = enc[i].valid && !s_stall[i].stalled;
        }
        speed_loop_state_t gate = speed_loop_gate_update(
            &s_gate, s_loop_requested, enc_ok, MOTOR_COUNT, now);

        for (int i = 0; i < MOTOR_COUNT; i++) {
            s_outputs[i] = motor_channel_step(&s_channels[i], now,
                                              CONTROL_PERIOD_MS);
            s_duty[i] = speed_ctrl_duty(&s_pi[i], &s_params, &CURVES[i], gate,
                                        s_channels[i].mode, &s_outputs[i],
                                        enc[i].rpm, CONTROL_PERIOD_MS / 1000.0f,
                                        &s_loop[i]);
            motor_driver_set(i, s_duty[i]);

            enc_stall_update(&s_stall[i], fabsf(s_duty[i]), fabsf(enc[i].rpm),
                             enc[i].valid, now);
        }
        if (s_log_on) log_push(now, enc);
        xSemaphoreGive(s_lock);
    }
}

void motor_task_start(void)
{
    motor_driver_init();
    encoders_init();

    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) abort();
    for (int i = 0; i < MOTOR_COUNT; i++) {
        motor_channel_init(&s_channels[i], &CURVES[i]);
        speed_pi_reset(&s_pi[i]);
    }
    speed_loop_gate_init(&s_gate);

    if (xTaskCreate(control_task, "motor_ctrl", CONTROL_STACK_BYTES, NULL,
                    CONTROL_TASK_PRIO, NULL) != pdPASS) {
        abort();
    }
}

void motor_task_apply(const motor_cmd_t *cmd)
{
    if (cmd->stop) {
        motor_task_stop_all();
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    uint32_t now = now_ms();
    for (int i = 0; i < MOTOR_COUNT; i++) {
        if (cmd->set[i]) {
            motor_channel_command(&s_channels[i], cmd->mode[i],
                                  cmd->value[i], now);
        }
    }
    xSemaphoreGive(s_lock);
}

void motor_task_stop_all(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < MOTOR_COUNT; i++) {
        motor_channel_stop(&s_channels[i]);
        s_outputs[i] = (motor_output_t){0};
        s_duty[i] = 0.0f;
        speed_pi_reset(&s_pi[i]);
        motor_driver_set(i, 0.0f);
    }
    xSemaphoreGive(s_lock);
}

void motor_task_get_status(motor_status_t out[MOTOR_COUNT])
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < MOTOR_COUNT; i++) {
        out[i] = (motor_status_t){
            .mode      = s_channels[i].mode,
            .target    = s_channels[i].target,
            .duty_pct  = s_duty[i],
            .duty_ff   = s_outputs[i].duty_pct,
            .pi_i      = s_pi[i].i,
            .rpm_ref   = s_outputs[i].rpm_ref,
            .rpm_model = (float)s_pi[i].dir * s_pi[i].rm,
            .rpm_est   = s_outputs[i].rpm_est,
            .loop      = s_loop[i],
            .timed_out = s_channels[i].timed_out,
            .stalled   = s_stall[i].stalled,
        };
        encoders_get(i, &out[i].enc);
    }
    xSemaphoreGive(s_lock);
}

void motor_task_set_closed_loop(bool on)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_loop_requested = on;
    xSemaphoreGive(s_lock);
}

bool motor_task_closed_loop_requested(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool on = s_loop_requested;
    xSemaphoreGive(s_lock);
    return on;
}

void motor_task_tune(const motor_tune_t *t)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (t->set_kp)      s_params.kp = t->kp;
    if (t->set_ki)      s_params.ki = t->ki;
    if (t->set_i_max)   s_params.i_max = t->i_max;
    if (t->set_tau_ref) s_params.tau_ref_s = t->tau_ref_ms / 1000.0f;
    if (t->set_lazo)    s_loop_requested = t->lazo;
    if (t->set_log && t->log != s_log_on) {
        // Al activarlo, empieza limpio: nada de muestras de la vez anterior.
        s_log_on = t->log;
        s_log_count = 0;
    }
    xSemaphoreGive(s_lock);
}

void motor_task_get_tuning(motor_tuning_t *out)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = (motor_tuning_t){
        .pi          = s_params,
        .lazo_pedido = s_loop_requested,
        .log         = s_log_on,
    };
    xSemaphoreGive(s_lock);
}

int motor_task_log_read(motor_log_sample_t *dst, int max)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int n = s_log_count < max ? s_log_count : max;
    int tail = (s_log_head - s_log_count + MOTOR_LOG_LEN) % MOTOR_LOG_LEN;
    for (int k = 0; k < n; k++) {
        dst[k] = s_log[(tail + k) % MOTOR_LOG_LEN];
    }
    s_log_count -= n;
    xSemaphoreGive(s_lock);
    return n;
}
