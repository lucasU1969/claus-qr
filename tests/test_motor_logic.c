#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "motor_logic.h"
#include "config.h"

static const curve_point_t PTS[] = { {50, 70}, {100, 80}, {200, 100} };
static const motor_curve_t CURVE = { PTS, 3 };

#define NEAR(a, b) (fabsf((a) - (b)) < 0.01f)
#define DT CONTROL_PERIOD_MS

// Corre `ms` de control, renovando el comando para que no venza.
static motor_output_t run(motor_channel_t *ch, motor_mode_t mode, float value,
                          uint32_t *now, uint32_t ms)
{
    motor_output_t o = {0};
    for (uint32_t t = 0; t < ms; t += DT) {
        motor_channel_command(ch, mode, value, *now);
        *now += DT;
        o = motor_channel_step(ch, *now, DT);
    }
    return o;
}

static void test_curve(void)
{
    assert(NEAR(curve_duty_from_rpm(&CURVE, 0), 0));
    assert(NEAR(curve_duty_from_rpm(&CURVE, 10), 70));    // satura abajo
    assert(NEAR(curve_duty_from_rpm(&CURVE, 75), 75));    // interpola
    assert(NEAR(curve_duty_from_rpm(&CURVE, 150), 90));
    assert(NEAR(curve_duty_from_rpm(&CURVE, 999), 100));  // satura arriba
    assert(NEAR(curve_rpm_from_duty(&CURVE, 69), 0));     // zona muerta
    assert(NEAR(curve_rpm_from_duty(&CURVE, 90), 150));
    assert(NEAR(curve_rpm_from_duty(&CURVE, 100), 200));
}

static void test_ramp_and_clamp(void)
{
    motor_channel_t ch;
    uint32_t now = 1000;
    motor_channel_init(&ch, &CURVE);

    motor_output_t o = run(&ch, MOTOR_MODE_RPM, 150, &now, 100);
    assert(o.rpm_est < 150);                 // todavia en rampa
    // La referencia es la rampa: 100 ms a RAMP_RPM_PER_S desde 0. Esta debajo
    // de la rpm minima de la curva, pero el duty ya es el de arranque.
    assert(NEAR(o.rpm_ref, RAMP_RPM_PER_S * 0.1f) && NEAR(o.rpm_ref, ch.ramped));
    assert(NEAR(o.duty_pct, 70));
    o = run(&ch, MOTOR_MODE_RPM, 150, &now, 2000);
    assert(NEAR(o.rpm_est, 150) && NEAR(o.duty_pct, 90));
    assert(NEAR(o.rpm_ref, 150));

    o = run(&ch, MOTOR_MODE_RPM, 999, &now, 2000);
    assert(NEAR(ch.target, 200) && NEAR(o.duty_pct, 100));
    o = run(&ch, MOTOR_MODE_RPM, 10, &now, 2000);
    assert(NEAR(ch.target, 50) && NEAR(o.duty_pct, 70));
    o = run(&ch, MOTOR_MODE_RPM, 0, &now, 2000);
    assert(NEAR(o.duty_pct, 0) && NEAR(o.rpm_ref, 0));
}

static void test_timeout(void)
{
    motor_channel_t ch;
    uint32_t now = 1000;
    motor_channel_init(&ch, &CURVE);
    run(&ch, MOTOR_MODE_RPM, 100, &now, 2000);

    motor_output_t o = motor_channel_step(&ch, ch.last_cmd_ms + CMD_TIMEOUT_MS - 1, DT);
    assert(o.duty_pct > 0 && !ch.timed_out);
    o = motor_channel_step(&ch, ch.last_cmd_ms + CMD_TIMEOUT_MS, DT);
    assert(NEAR(o.duty_pct, 0) && ch.timed_out && NEAR(o.rpm_ref, 0));
}

static void test_timeout_across_wraparound(void)
{
    motor_channel_t ch;
    uint32_t now = UINT32_MAX - 500;
    motor_channel_init(&ch, &CURVE);
    motor_output_t o = run(&ch, MOTOR_MODE_RPM, 100, &now, 2000);
    assert(NEAR(o.rpm_est, 100));
}

// Al invertir: nunca salta de un sentido al otro sin la pausa.
static void check_reversal(motor_channel_t *ch, uint32_t *now)
{
    uint32_t last_forward = *now, first_backward = 0;
    for (int i = 0; i < 400 && !first_backward; i++) {
        motor_channel_command(ch, MOTOR_MODE_RPM, -100, *now);
        *now += DT;
        motor_output_t o = motor_channel_step(ch, *now, DT);
        // La referencia va siempre en el sentido del duty: 0 en la pausa.
        assert((o.rpm_ref > 0) == (o.duty_pct > 0));
        assert((o.rpm_ref < 0) == (o.duty_pct < 0));
        if (o.duty_pct > 0) last_forward = *now;
        if (o.duty_pct < 0) first_backward = *now;
    }
    assert(first_backward);
    assert(first_backward - last_forward >= REVERSE_HOLD_MS);
}

static void test_reversal(void)
{
    motor_channel_t ch;
    uint32_t now = 1000;
    motor_channel_init(&ch, &CURVE);
    run(&ch, MOTOR_MODE_RPM, 100, &now, 2000);
    check_reversal(&ch, &now);

    // Tambien despues de una parada inmediata.
    motor_channel_init(&ch, &CURVE);
    run(&ch, MOTOR_MODE_RPM, 100, &now, 2000);
    motor_channel_stop(&ch);
    check_reversal(&ch, &now);
}

static void test_duty_mode(void)
{
    motor_channel_t ch;
    uint32_t now = 1000;
    motor_channel_init(&ch, &CURVE);
    motor_output_t o = run(&ch, MOTOR_MODE_DUTY, -40, &now, 2000);
    assert(NEAR(o.duty_pct, -40) && NEAR(o.rpm_est, 0));  // zona muerta
    assert(NEAR(o.rpm_ref, 0));                           // sin referencia
    o = run(&ch, MOTOR_MODE_DUTY, 500, &now, 4000);
    assert(NEAR(o.duty_pct, MOTOR_MAX_DUTY_PCT));
    o = run(&ch, MOTOR_MODE_RPM, 200, &now, DT);           // cambio sin salto
    assert(NEAR(o.duty_pct, 100) && NEAR(o.rpm_ref, 200));
}

int main(void)
{
    test_curve();
    test_ramp_and_clamp();
    test_timeout();
    test_timeout_across_wraparound();
    test_reversal();
    test_duty_mode();
    puts("motor_logic: OK");
    return 0;
}
