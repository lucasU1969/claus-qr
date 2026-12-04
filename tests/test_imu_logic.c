#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "imu_logic.h"
#include "config.h"

static int near(float a, float b, float tol) { return fabsf(a - b) < tol; }

static void body(const float s[3], imu_axis_t f, imu_axis_t u, float b[3])
{
    imu_to_body(s, f, u, b);
}

int main(void)
{
    float b[3];

    // ---- Ejes ----
    assert(imu_axes_valid(IMU_AXIS_X_POS, IMU_AXIS_Z_POS));
    assert(imu_axes_valid(IMU_AXIS_Y_NEG, IMU_AXIS_X_POS));
    assert(!imu_axes_valid(IMU_AXIS_X_POS, IMU_AXIS_X_NEG));
    assert(!imu_axes_valid(IMU_AXIS_Z_POS, IMU_AXIS_Z_POS));

    // Montaje "normal": X a proa, Z arriba -> izquierda es +Y.
    const float s[3] = { 1.0f, 2.0f, 3.0f };
    body(s, IMU_AXIS_X_POS, IMU_AXIS_Z_POS, b);
    assert(near(b[0], 1, 1e-6f) && near(b[1], 2, 1e-6f) && near(b[2], 3, 1e-6f));

    // Y a proa, Z arriba: izquierda = z x y = -x.
    body(s, IMU_AXIS_Y_POS, IMU_AXIS_Z_POS, b);
    assert(near(b[0], 2, 1e-6f) && near(b[1], -1, 1e-6f) && near(b[2], 3, 1e-6f));

    // Montado al reves (componentes abajo), X a proa: izquierda = -z x x = -y.
    body(s, IMU_AXIS_X_POS, IMU_AXIS_Z_NEG, b);
    assert(near(b[0], 1, 1e-6f) && near(b[1], -2, 1e-6f) && near(b[2], -3, 1e-6f));

    // Parado (X arriba), -Y a proa: izquierda = x x -y = -z.
    body(s, IMU_AXIS_Y_NEG, IMU_AXIS_X_POS, b);
    assert(near(b[0], -2, 1e-6f) && near(b[1], -3, 1e-6f) && near(b[2], 1, 1e-6f));

    // ---- Calibracion ----
    imu_cal_t cal;
    float bias[3], acc_mean[3];
    const float g_still[3] = { -6.9f, 0.5f, 1.0f };   // bias como el de la P03
    const float a_flat[3]  = { 0.0f, 0.0f, 1.0f };

    imu_cal_reset(&cal);
    for (int i = 0; i < IMU_CAL_SAMPLES - 1; i++) {
        assert(imu_cal_add(&cal, g_still, a_flat, bias, acc_mean) ==
               IMU_CAL_PENDING);
    }
    assert(imu_cal_add(&cal, g_still, a_flat, bias, acc_mean) == IMU_CAL_DONE);
    assert(near(bias[0], -6.9f, 1e-4f) && near(bias[2], 1.0f, 1e-4f));
    assert(near(acc_mean[2], 1.0f, 1e-4f));

    // Ruido chico no molesta; moverlo reinicia.
    imu_cal_reset(&cal);
    for (int i = 0; i < 50; i++) {
        const float g[3] = { -6.9f + (i % 2 ? 0.3f : -0.3f), 0.5f, 1.0f };
        assert(imu_cal_add(&cal, g, a_flat, bias, acc_mean) == IMU_CAL_PENDING);
    }
    const float g_moved[3] = { -6.9f, 0.5f, 1.0f + 2 * IMU_CAL_MAX_RANGE_DPS };
    assert(imu_cal_add(&cal, g_moved, a_flat, bias, acc_mean) == IMU_CAL_MOVED);
    assert(cal.n == 0);

    const float g_nan[3] = { NAN, 0, 0 };
    assert(imu_cal_add(&cal, g_nan, a_flat, bias, acc_mean) == IMU_CAL_MOVED);

    // ---- Rumbo ----
    assert(near(imu_wrap360(370.0f), 10.0f, 1e-4f));
    assert(near(imu_wrap360(-10.0f), 350.0f, 1e-4f));
    assert(imu_wrap360(360.0f) == 0.0f);
    assert(imu_wrap360(NAN) == 0.0f);

    imu_att_t att;
    imu_att_reset(&att);

    // Girar a estribor (sentido horario visto desde arriba) es giroscopio
    // negativo en z: 10 grad/s durante 9 s -> rumbo 90.
    const float turn_right[3] = { 0, 0, -10.0f };
    for (int i = 0; i < 900; i++) imu_att_update(&att, turn_right, a_flat, 0.01f);
    assert(near(att.heading_deg, 90.0f, 0.05f));
    assert(near(att.yaw_rate_dps, 10.0f, 1e-4f));

    // Volver a babor 100 grados: pasa por 0 y queda en 350.
    const float turn_left[3] = { 0, 0, 10.0f };
    for (int i = 0; i < 1000; i++) imu_att_update(&att, turn_left, a_flat, 0.01f);
    assert(near(att.heading_deg, 350.0f, 0.05f));

    // Un dt absurdo (la task se colgo) no se integra.
    float before = att.heading_deg;
    imu_att_update(&att, turn_left, a_flat, 5.0f);
    assert(att.heading_deg == before);

    // ---- Inclinacion ----
    // Estribor 30 grados abajo: la gravedad aparece en +izquierda.
    imu_att_reset(&att);
    const float zero[3] = { 0, 0, 0 };
    const float roll30[3] = { 0, sinf(30 * 0.0174533f), cosf(30 * 0.0174533f) };
    imu_att_update(&att, zero, roll30, 0.01f);
    assert(near(att.roll_deg, 30.0f, 0.01f) && near(att.pitch_deg, 0.0f, 0.01f));

    // Proa 20 grados arriba, con filtro: llega de a poco.
    const float pitch20[3] = { sinf(20 * 0.0174533f), 0, cosf(20 * 0.0174533f) };
    imu_att_update(&att, zero, pitch20, 0.01f);
    assert(att.pitch_deg > 0.0f && att.pitch_deg < 20.0f);
    for (int i = 0; i < 200; i++) imu_att_update(&att, zero, pitch20, 0.01f);
    assert(near(att.pitch_deg, 20.0f, 0.05f) && near(att.roll_deg, 0.0f, 0.05f));

    puts("imu_logic: OK");
    return 0;
}
