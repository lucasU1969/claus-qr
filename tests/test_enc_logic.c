#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "enc_logic.h"
#include "config.h"

#define NEAR(a, b, tol)  (fabsf((float)(a) - (float)(b)) <= (tol))

// Angulo del AS5600 para un eje que gira a rpm constante desde el angulo a0.
static uint16_t angle_at(float rpm, uint32_t t_us, uint16_t a0)
{
    double turns = rpm / 60.0 * (t_us / 1e6);
    long counts = lround(turns * ENC_COUNTS_PER_REV) + a0;
    long m = counts % ENC_COUNTS_PER_REV;
    if (m < 0) m += ENC_COUNTS_PER_REV;
    return (uint16_t)m;
}

// Corre n muestras cada period_us (con jitter opcional) y devuelve el maximo
// error de la rpm filtrada respecto de `rpm`, contando desde que es valida.
static float run_constant(enc_est_t *e, float rpm, int n, uint32_t period_us,
                          uint32_t jitter_us, uint16_t a0, uint32_t *t_us)
{
    float max_err = 0.0f;
    for (int i = 0; i < n; i++) {
        // Jitter determinista: -j, 0, +j, ...
        uint32_t t = *t_us + (uint32_t)(((i % 3) - 1) * (int)jitter_us);
        enc_est_sample(e, angle_at(rpm, t, a0), t);
        if (e->valid) {
            float err = fabsf(e->rpm - rpm);
            if (err > max_err) max_err = err;
        }
        *t_us += period_us;
    }
    return max_err;
}

static void test_registers(void)
{
    assert(enc_raw_from_bytes(0x0F, 0xFF) == 4095);
    assert(enc_raw_from_bytes(0xF7, 0x51) == 0x751);   // nibble alto basura
    assert(enc_raw_from_bytes(0x00, 0x00) == 0);

    assert(enc_magnet_from_status(0x20) == ENC_MAGNET_OK);
    assert(enc_magnet_from_status(0x30) == ENC_MAGNET_WEAK);
    assert(enc_magnet_from_status(0x28) == ENC_MAGNET_STRONG);
    assert(enc_magnet_from_status(0x00) == ENC_MAGNET_NONE);
    assert(enc_magnet_from_status(0x18) == ENC_MAGNET_NONE);   // sin MD
}

static void test_window_and_first_estimate(void)
{
    enc_est_t e;
    enc_est_init(&e, +1, 2, 0.0f, 5);
    assert(!e.valid && !e.sensor_ok);

    // Ventana de 2: hace falta la muestra de hace 2 periodos.
    uint32_t t = 0;
    enc_est_sample(&e, angle_at(60, t, 0), t); t += 10000;
    assert(!e.valid && e.sensor_ok);
    enc_est_sample(&e, angle_at(60, t, 0), t); t += 10000;
    assert(!e.valid);
    enc_est_sample(&e, angle_at(60, t, 0), t);
    assert(e.valid && NEAR(e.rpm, 60, 1.0f));
}

static void test_constant_speed(void)
{
    enc_est_t e;
    uint32_t t;

    // 60 y 214 RPM, varias vueltas con el salto 4095 -> 0: sin picos.
    enc_est_init(&e, +1, 2, 0.0f, 5);
    t = 0;
    assert(run_constant(&e, 60.0f, 500, 10000, 0, 4000, &t) < 1.5f);
    enc_est_init(&e, +1, 2, 0.0f, 5);
    t = 0;
    assert(run_constant(&e, 214.0f, 500, 10000, 0, 100, &t) < 1.5f);

    // Para atras, cruzando 0 -> 4095.
    enc_est_init(&e, +1, 2, 0.0f, 5);
    t = 0;
    assert(run_constant(&e, -90.0f, 500, 10000, 0, 50, &t) < 1.5f);
    assert(e.rpm < 0);

    // Con jitter de +-3 ms en el instante de lectura: el tiempo real lo
    // absorbe.
    enc_est_init(&e, +1, 2, 0.0f, 5);
    t = 5000;
    assert(run_constant(&e, 120.0f, 500, 10000, 3000, 0, &t) < 2.0f);

    // Signo invertido.
    enc_est_init(&e, -1, 2, 0.0f, 5);
    t = 0;
    run_constant(&e, 100.0f, 50, 10000, 0, 0, &t);
    assert(NEAR(e.rpm, -100, 1.5f));

    // Quieto: 0 exacto.
    enc_est_init(&e, +1, 2, 20.0f, 5);
    t = 0;
    assert(run_constant(&e, 0.0f, 50, 10000, 0, 1234, &t) == 0.0f);
}

static void test_position(void)
{
    enc_est_t e;
    enc_est_init(&e, +1, 2, 20.0f, 5);
    uint32_t t = 0;
    // 60 RPM = 1 vuelta/s: 3 s -> 3 vueltas.
    run_constant(&e, 60.0f, 301, 10000, 0, 2000, &t);
    assert(NEAR(e.position, 3 * ENC_COUNTS_PER_REV, 2));

    // Vuelve 1 vuelta para atras.
    for (int i = 0; i < 101; i++) {
        uint32_t tt = 3000000u + (uint32_t)i * 10000u;
        // De 3 vueltas a 2: angulo = 2000 + 4096*(3 - i/100) mod 4096.
        long counts = 2000 + 3L * ENC_COUNTS_PER_REV -
                      lround(i / 100.0 * ENC_COUNTS_PER_REV);
        enc_est_sample(&e, (uint16_t)(counts % ENC_COUNTS_PER_REV), tt);
    }
    assert(NEAR(e.position, 2 * ENC_COUNTS_PER_REV, 2));
}

static void test_filter(void)
{
    // tau = 0: igual a la cruda.
    enc_est_t e;
    enc_est_init(&e, +1, 2, 0.0f, 5);
    uint32_t t = 0;
    run_constant(&e, 80.0f, 20, 10000, 0, 0, &t);
    assert(e.rpm == e.rpm_raw);

    // tau = 50 ms: ante un salto de velocidad, la filtrada queda entre la
    // anterior y la cruda, y converge.
    enc_est_init(&e, +1, 1, 50.0f, 5);
    t = 0;
    uint16_t a = 0;
    long pos = 0;
    for (int i = 0; i < 50; i++) {          // 60 RPM: 40.96 cuentas / 10 ms
        pos += 41;
        a = (uint16_t)(pos % ENC_COUNTS_PER_REV);
        enc_est_sample(&e, a, t); t += 10000;
    }
    float before = e.rpm;
    assert(NEAR(before, 60, 1.0f));
    pos += 82;                               // salto a ~120 RPM
    enc_est_sample(&e, (uint16_t)(pos % ENC_COUNTS_PER_REV), t); t += 10000;
    assert(e.rpm > before && e.rpm < e.rpm_raw);
    // Un paso de 10 ms con tau 50 ms: alpha = 10/60.
    assert(NEAR(e.rpm, before + (e.rpm_raw - before) / 6.0f, 0.1f));
    for (int i = 0; i < 60; i++) {
        pos += 82;
        enc_est_sample(&e, (uint16_t)(pos % ENC_COUNTS_PER_REV), t);
        t += 10000;
    }
    assert(NEAR(e.rpm, 120, 1.5f));
}

static void test_failures(void)
{
    enc_est_t e;
    enc_est_init(&e, +1, 2, 0.0f, 5);
    uint32_t t = 0;
    run_constant(&e, 60.0f, 20, 10000, 0, 0, &t);
    assert(e.valid);
    int32_t pos = e.position;

    // Menos fallas que el limite: sigue valida, y al volver no hay salto.
    for (int i = 0; i < 4; i++) { enc_est_fail(&e); t += 10000; }
    assert(e.valid && e.sensor_ok);
    run_constant(&e, 60.0f, 1, 10000, 0, 0, &t);
    assert(e.valid && NEAR(e.rpm, 60, 1.5f));

    // Llegando al limite: caido, rpm 0, odometria conservada.
    for (int i = 0; i < 5; i++) { enc_est_fail(&e); t += 10000; }
    assert(!e.valid && !e.sensor_ok && e.rpm == 0.0f);
    assert(e.position >= pos);
    pos = e.position;

    // Vuelve: resincroniza sin pico y sin sumar el giro que no vio.
    float max_err = run_constant(&e, 60.0f, 20, 10000, 0, 0, &t);
    assert(e.valid && e.sensor_ok && max_err < 1.5f);
    assert(NEAR(e.position - pos, 19 * 41, 20));

    // Resync manual (iman perdido): invalida hasta llenar la ventana.
    enc_est_resync(&e);
    assert(!e.valid);
    run_constant(&e, 60.0f, 3, 10000, 0, 0, &t);
    assert(e.valid);
}

static void test_gap(void)
{
    enc_est_t e;
    enc_est_init(&e, +1, 2, 0.0f, 5);
    uint32_t t = 0;
    run_constant(&e, 200.0f, 20, 10000, 0, 0, &t);
    assert(e.valid);
    // Hueco de 200 ms (a 200 RPM son 2/3 de vuelta: el delta seria ambiguo).
    t += 200000;
    enc_est_sample(&e, angle_at(200, t, 0), t);
    assert(!e.valid);
    t += 10000;
    float max_err = run_constant(&e, 200.0f, 10, 10000, 0, 0, &t);
    assert(e.valid && max_err < 1.5f);
}

static void test_time_wrap(void)
{
    // El reloj de us en 32 bits da la vuelta cada ~71 min.
    enc_est_t e;
    enc_est_init(&e, +1, 2, 0.0f, 5);
    uint32_t t = 0xFFFFFFFFu - 25000u;
    long pos = 0;
    for (int i = 0; i < 10; i++) {
        pos += 41;
        enc_est_sample(&e, (uint16_t)(pos % ENC_COUNTS_PER_REV), t);
        t += 10000;
    }
    assert(e.valid && NEAR(e.rpm, 60, 1.0f));
}

static void test_stall(void)
{
    enc_stall_t s = {0};
    const float hi = ENC_STALL_DUTY_PCT + 5.0f;

    // Duty bajo y quieto: normal (zona muerta, o frenando).
    assert(!enc_stall_update(&s, ENC_STALL_DUTY_PCT - 1.0f, 0, true, 0));
    assert(!enc_stall_update(&s, ENC_STALL_DUTY_PCT - 1.0f, 0, true, 5000));
    // Duty 0 y girando (inercia, helice arrastrada): normal.
    assert(!enc_stall_update(&s, 0, 150, true, 6000));

    // Duty alto y quieto: trabado despues de ENC_STALL_MS.
    assert(!enc_stall_update(&s, hi, 0, true, 10000));
    assert(!enc_stall_update(&s, hi, 1, true, 10000 + ENC_STALL_MS - 10));
    assert(enc_stall_update(&s, hi, 1, true, 10000 + ENC_STALL_MS));
    // Gira: se limpia enseguida.
    assert(!enc_stall_update(&s, hi, 80, true, 10000 + ENC_STALL_MS + 10));
    // Sin rpm valida no se juzga (eso es una falla del encoder, no traba).
    assert(!enc_stall_update(&s, hi, 0, false, 20000));
    assert(!enc_stall_update(&s, hi, 0, false, 20000 + 2 * ENC_STALL_MS));
}

int main(void)
{
    test_registers();
    test_window_and_first_estimate();
    test_constant_speed();
    test_position();
    test_filter();
    test_failures();
    test_gap();
    test_time_wrap();
    test_stall();
    puts("enc_logic: OK");
    return 0;
}
