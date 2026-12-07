#include "imu_monitor.h"
#include "imu_logic.h"
#include "mpu6050.h"
#include "mqtt_link.h"
#include "config.h"

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

_Static_assert((IMU_FORWARD) / 2 != (IMU_UP) / 2,
               "IMU_FORWARD e IMU_UP tienen que ser ejes distintos");

#define IMU_TASK_PRIO    5
#define IMU_STACK_BYTES  4096
#define LOG_EVERY_MS     2000
#define RETRY_MS         1000
#define POWER_UP_MS      150    // el MPU tarda >= 103 ms en arrancar (P03)

static const char *TAG = "imu";

static imu_status_t s_status;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

static void set_status(const imu_status_t *st)
{
    taskENTER_CRITICAL(&s_lock);
    s_status = *st;
    taskEXIT_CRITICAL(&s_lock);
}

static void set_state(imu_state_t state)
{
    taskENTER_CRITICAL(&s_lock);
    s_status.state = state;
    taskEXIT_CRITICAL(&s_lock);
}

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

// Lectura en unidades fisicas, en ejes del sensor.
static esp_err_t read_units(float gyro_dps[3], float acc_g[3])
{
    mpu_raw_t raw;
    esp_err_t err = mpu_read(&raw);
    if (err != ESP_OK) return err;
    for (int i = 0; i < 3; i++) {
        gyro_dps[i] = raw.gyro[i] / MPU_GYRO_LSB_PER_DPS;
        acc_g[i]    = raw.acc[i] / MPU_ACC_LSB_PER_G;
    }
    return ESP_OK;
}

// Quieto, la gravedad tiene que caer sobre el eje configurado como arriba.
static void check_mounting(const float acc_mean[3])
{
    float body[3];
    imu_to_body(acc_mean, IMU_FORWARD, IMU_UP, body);
    if (body[2] < 0.8f) {
        ESP_LOGW(TAG, "la gravedad no cae sobre IMU_UP (sensor x=%.2f y=%.2f "
                      "z=%.2f g): revisar IMU_FORWARD / IMU_UP en config.h",
                 acc_mean[0], acc_mean[1], acc_mean[2]);
    }
}

// Promedia el giroscopio con el barco quieto. false si el sensor deja de
// responder.
static bool calibrate(float bias[3])
{
    set_state(IMU_STATE_CALIBRATING);
    ESP_LOGI(TAG, "calibrando el giroscopio: no mover el barco");

    imu_cal_t cal;
    imu_cal_reset(&cal);
    int fails = 0;
    uint32_t last_warn = 0;
    TickType_t last = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(IMU_SAMPLE_MS));
        float gyro[3], acc[3], acc_mean[3];
        if (read_units(gyro, acc) != ESP_OK) {
            if (++fails >= IMU_MAX_FAILS) return false;
            continue;
        }
        fails = 0;

        switch (imu_cal_add(&cal, gyro, acc, bias, acc_mean)) {
        case IMU_CAL_DONE:
            ESP_LOGI(TAG, "bias del giroscopio: x=%.2f y=%.2f z=%.2f grad/s",
                     bias[0], bias[1], bias[2]);
            check_mounting(acc_mean);
            return true;
        case IMU_CAL_MOVED:
            if (now_ms() - last_warn >= LOG_EVERY_MS) {
                last_warn = now_ms();
                ESP_LOGW(TAG, "se movio durante la calibracion: reintentando");
            }
            break;
        case IMU_CAL_PENDING:
            break;
        }
    }
}

static void publish(const imu_status_t *st)
{
    char msg[160];
    int n = snprintf(msg, sizeof msg,
        "{\"rumbo\":%.1f,\"giro_dps\":%.1f,\"roll\":%.1f,\"pitch\":%.1f,"
        "\"estado\":\"%s\",\"ts_ms\":%lu}",
        st->heading_deg, st->yaw_rate_dps, st->roll_deg, st->pitch_deg,
        imu_state_name(st->state), (unsigned long)now_ms());
    if (n > 0 && n < (int)sizeof msg) {
        mqtt_link_publish(TOPIC_IMU_STATE, msg, n);
    }
}

// Mide hasta que el sensor deja de responder IMU_MAX_FAILS veces seguidas.
static void run(const float bias[3], imu_att_t *att)
{
    int fails = 0;
    int64_t prev_us = esp_timer_get_time();
    uint32_t last_pub = 0, last_log = 0;
    TickType_t last = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(IMU_SAMPLE_MS));
        float gyro[3], acc[3];
        if (read_units(gyro, acc) != ESP_OK) {
            if (++fails >= IMU_MAX_FAILS) return;
            continue;
        }
        fails = 0;

        // dt real: si una lectura se demora, el rumbo no pierde ese tiempo.
        int64_t t_us = esp_timer_get_time();
        float dt = (t_us - prev_us) / 1e6f;
        prev_us = t_us;

        for (int i = 0; i < 3; i++) gyro[i] -= bias[i];
        float gyro_b[3], acc_b[3];
        imu_to_body(gyro, IMU_FORWARD, IMU_UP, gyro_b);
        imu_to_body(acc, IMU_FORWARD, IMU_UP, acc_b);
        imu_att_update(att, gyro_b, acc_b, dt);

        const imu_status_t st = {
            .state        = IMU_STATE_OK,
            .ts_ms        = now_ms(),
            .heading_deg  = att->heading_deg,
            .yaw_rate_dps = att->yaw_rate_dps,
            .roll_deg     = att->roll_deg,
            .pitch_deg    = att->pitch_deg,
        };
        set_status(&st);

        uint32_t now = now_ms();
        if (now - last_log >= LOG_EVERY_MS) {
            last_log = now;
            ESP_LOGI(TAG, "rumbo %.1f  giro %.1f grad/s  roll %.1f  pitch %.1f",
                     st.heading_deg, st.yaw_rate_dps, st.roll_deg,
                     st.pitch_deg);
        }
        if (now - last_pub >= IMU_PUBLISH_MS) {
            last_pub = now;
            publish(&st);
        }
    }
}

static void imu_task(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(POWER_UP_MS));

    float bias[3];
    bool calibrated = false;
    imu_att_t att;
    imu_att_reset(&att);

    while (1) {
        // Conectar (o reconectar despues de una falla). Solo el primer
        // intento fallido se informa; despues reintenta en silencio.
        bool first = true;
        while (mpu_init(first) != ESP_OK) {
            if (first) ESP_LOGW(TAG, "sin IMU: reintentando cada %d ms", RETRY_MS);
            first = false;
            set_state(IMU_STATE_FAIL);
            imu_status_t st;
            imu_monitor_get(&st);
            publish(&st);
            vTaskDelay(pdMS_TO_TICKS(RETRY_MS));
        }
        // Se calibra una sola vez: despues de una falla el barco puede estar
        // andando, y se sigue con el bias y el rumbo que habia.
        if (!calibrated) {
            if (!calibrate(bias)) continue;
            calibrated = true;
        }
        run(bias, &att);

        ESP_LOGE(TAG, "el MPU-6050 dejo de responder: reiniciando el bus");
        set_state(IMU_STATE_FAIL);
    }
}

void imu_monitor_start(void)
{
    if (xTaskCreate(imu_task, "imu", IMU_STACK_BYTES, NULL, IMU_TASK_PRIO,
                    NULL) != pdPASS) {
        ESP_LOGE(TAG, "no se pudo crear la task");
    }
}

void imu_monitor_get(imu_status_t *out)
{
    taskENTER_CRITICAL(&s_lock);
    *out = s_status;
    taskEXIT_CRITICAL(&s_lock);
}

const char *imu_state_name(imu_state_t s)
{
    switch (s) {
    case IMU_STATE_INIT:        return "iniciando";
    case IMU_STATE_CALIBRATING: return "calibrando";
    case IMU_STATE_OK:          return "ok";
    case IMU_STATE_FAIL:        return "falla";
    }
    return "?";
}
