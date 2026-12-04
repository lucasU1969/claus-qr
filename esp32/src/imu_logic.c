#include "imu_logic.h"
#include "config.h"

#include <math.h>

#define RAD_TO_DEG  57.29577951f

// Vector unitario del sensor para cada eje.
static void axis_vec(imu_axis_t a, float v[3])
{
    v[0] = v[1] = v[2] = 0.0f;
    v[a / 2] = (a % 2 == 0) ? 1.0f : -1.0f;
}

static float dot(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

bool imu_axes_valid(imu_axis_t forward, imu_axis_t up)
{
    return forward >= IMU_AXIS_X_POS && forward <= IMU_AXIS_Z_NEG &&
           up >= IMU_AXIS_X_POS && up <= IMU_AXIS_Z_NEG &&
           forward / 2 != up / 2;
}

void imu_to_body(const float s[3], imu_axis_t forward, imu_axis_t up,
                 float b[3])
{
    float f[3], u[3];
    axis_vec(forward, f);
    axis_vec(up, u);
    // izquierda = arriba x adelante (terna derecha: x adelante, y izquierda,
    // z arriba).
    const float l[3] = {
        u[1] * f[2] - u[2] * f[1],
        u[2] * f[0] - u[0] * f[2],
        u[0] * f[1] - u[1] * f[0],
    };
    b[0] = dot(s, f);
    b[1] = dot(s, l);
    b[2] = dot(s, u);
}

void imu_cal_reset(imu_cal_t *c)
{
    *c = (imu_cal_t){0};
}

imu_cal_result_t imu_cal_add(imu_cal_t *c, const float gyro[3],
                             const float acc[3], float bias[3],
                             float acc_mean[3])
{
    for (int i = 0; i < 3; i++) {
        if (!isfinite(gyro[i]) || !isfinite(acc[i])) {
            imu_cal_reset(c);
            return IMU_CAL_MOVED;
        }
        if (c->n == 0 || gyro[i] < c->gyro_min[i]) c->gyro_min[i] = gyro[i];
        if (c->n == 0 || gyro[i] > c->gyro_max[i]) c->gyro_max[i] = gyro[i];
        c->gyro_sum[i] += gyro[i];
        c->acc_sum[i]  += acc[i];
    }
    c->n++;

    for (int i = 0; i < 3; i++) {
        if (c->gyro_max[i] - c->gyro_min[i] > IMU_CAL_MAX_RANGE_DPS) {
            imu_cal_reset(c);
            return IMU_CAL_MOVED;
        }
    }
    if (c->n < IMU_CAL_SAMPLES) return IMU_CAL_PENDING;

    for (int i = 0; i < 3; i++) {
        bias[i]     = c->gyro_sum[i] / c->n;
        acc_mean[i] = c->acc_sum[i] / c->n;
    }
    imu_cal_reset(c);
    return IMU_CAL_DONE;
}

float imu_wrap360(float deg)
{
    if (!isfinite(deg)) return 0.0f;
    deg = fmodf(deg, 360.0f);
    if (deg < 0.0f) deg += 360.0f;
    if (deg >= 360.0f) deg = 0.0f;
    return deg;
}

void imu_att_reset(imu_att_t *a)
{
    *a = (imu_att_t){0};
}

void imu_att_update(imu_att_t *a, const float gyro[3], const float acc[3],
                    float dt_s)
{
    // El giroscopio mide positivo girando a babor; el rumbo, como una brujula, 
    // crece hacia estribor.
    a->yaw_rate_dps = isfinite(gyro[2]) ? -gyro[2] : 0.0f;
    if (dt_s > 0.0f && dt_s < 1.0f) {
        a->heading_deg = imu_wrap360(a->heading_deg + a->yaw_rate_dps * dt_s);
    }

    // Quieto, el acelerometro marca +1 g hacia arriba. Inclinado, parte de esa
    // gravedad aparece en adelante (pitch) o en izquierda (roll).
    float roll  = RAD_TO_DEG * atan2f(acc[1], acc[2]);
    float pitch = RAD_TO_DEG * atan2f(acc[0], sqrtf(acc[1] * acc[1] +
                                                    acc[2] * acc[2]));
    if (!isfinite(roll) || !isfinite(pitch)) return;
    if (!a->started) {
        a->started   = true;
        a->roll_deg  = roll;
        a->pitch_deg = pitch;
    } else {
        a->roll_deg  += IMU_TILT_ALPHA * (roll - a->roll_deg);
        a->pitch_deg += IMU_TILT_ALPHA * (pitch - a->pitch_deg);
    }
}
