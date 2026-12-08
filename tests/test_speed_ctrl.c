#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "speed_ctrl.h"
#include "config.h"

// La curva provisoria de motor_calibration.h.
static const curve_point_t PTS[] = {
    { 50, 75 }, { 66, 80 }, { 86, 85 }, { 106, 90 }, { 121, 95 }, { 128, 100 },
};
static const motor_curve_t CURVE = { PTS, 6 };

#define DT_MS  CONTROL_PERIOD_MS
#define DT_S   (CONTROL_PERIOD_MS / 1000.0f)
#define NEAR(a, b, tol)  (fabsf((float)(a) - (float)(b)) <= (tol))

static const speed_pi_params_t PRM = {
    .kp = 0.25f, .ki = 1.7f, .i_max = 25.0f, .duty_max = 100.0f,
    .tau_ref_s = 0.15f,
};

// ---- Planta simulada ----
// Motor de primer orden con zona muerta: en regimen gira gain * curva(duty)
// (gain != 1: la curva esta mal calibrada). La medicion llega con el retardo
// del encoder: un pasabajos de ~30 ms (ventana + filtro).
typedef struct {
    float gain, tau_s;
    float w;       // velocidad real, con signo
    float meas;    // lo que ve el encoder
} plant_t;

static void plant_step(plant_t *p, float duty)
{
    float w_prev = p->w;
    float sign = (duty > 0) - (duty < 0);
    float w_ss = sign * p->gain * curve_rpm_from_duty(&CURVE, fabsf(duty));
    p->w += (w_ss - p->w) * DT_S / p->tau_s;
    p->meas += (w_prev - p->meas) * DT_S / (DT_S + 0.02f);
}

typedef struct {
    motor_channel_t ch;
    speed_pi_t      pi;
    plant_t         plant;
    uint32_t        now;
    motor_output_t  out;
    float           duty;
} sim_t;

static void sim_init(sim_t *s, float gain, float tau_s)
{
    motor_channel_init(&s->ch, &CURVE);
    speed_pi_reset(&s->pi);
    s->plant = (plant_t){ .gain = gain, .tau_s = tau_s };
    s->now = 1000;
}

// Un periodo con el lazo cerrado (prm) o abierto (prm NULL: el duty de la
// curva, como hoy).
static void sim_step(sim_t *s, float target, const speed_pi_params_t *prm)
{
    motor_channel_command(&s->ch, MOTOR_MODE_RPM, target, s->now);
    s->now += DT_MS;
    s->out = motor_channel_step(&s->ch, s->now, DT_MS);
    s->duty = prm ? speed_pi_step(&s->pi, prm, &CURVE, s->out.rpm_ref,
                                  s->plant.meas, DT_S)
                  : s->out.duty_pct;
    plant_step(&s->plant, s->duty);
}

// Sobrepico maximo (RPM) desde que termina la rampa hasta ms.
static float run_overshoot(sim_t *s, float target, const speed_pi_params_t *prm,
                           int ms)
{
    float peak = 0.0f;
    for (int t = 0; t < ms; t += DT_MS) {
        sim_step(s, target, prm);
        if (fabsf(s->out.rpm_ref) >= fabsf(target) - 0.01f) {
            float over = (s->plant.w - target) * (target > 0 ? 1 : -1);
            if (over > peak) peak = over;
        }
    }
    return peak;
}

// ---- Un paso, con numeros ----

static void test_one_step(void)
{
    // Sin modelo de referencia, para ver la cuenta directa:
    // ref 90 -> ff = 86 %; medido 81 -> e = 9.
    speed_pi_params_t prm = PRM;
    prm.kp = 0.12f; prm.ki = 0.8f; prm.tau_ref_s = 0.0f;
    speed_pi_t pi = {0};
    pi.dir = 1;
    float d = speed_pi_step(&pi, &prm, &CURVE, 90, 81, 0.01f);
    // 86 + 0.12*9 + 0.8*9*0.01
    assert(NEAR(d, 86.0f + 1.08f + 0.072f, 1e-3f));
    assert(NEAR(pi.ff, 86, 1e-3f) && NEAR(pi.e, 9, 1e-3f) && !pi.saturated);

    // Para atras: el mismo modulo con el signo cambiado.
    speed_pi_t pi2 = {0};
    pi2.dir = -1;
    d = speed_pi_step(&pi2, &prm, &CURVE, -90, -81, 0.01f);
    assert(NEAR(d, -(86.0f + 1.08f + 0.072f), 1e-3f));
}

// ---- Referencia y modelo ----

static void test_reference(void)
{
    speed_pi_params_t prm = PRM;
    prm.tau_ref_s = 0.0f;

    // Arrancando, la rampa va por 20 RPM pero el ff ya es el de arranque:
    // la referencia efectiva es la rpm minima de la curva.
    speed_pi_t pi = {0};
    speed_pi_step(&pi, &prm, &CURVE, 20, 50, DT_S);
    assert(NEAR(pi.ref, 50, 1e-3f) && NEAR(pi.ff, 75, 1e-3f));
    assert(NEAR(pi.e, 0, 1e-3f));

    // Con modelo: desde motor quieto, rm arranca en 0 y sube con tau_ref.
    // El primer error es chico (no el salto entero a 50).
    speed_pi_reset(&pi);
    speed_pi_step(&pi, &PRM, &CURVE, 20, 0, DT_S);
    float first = 50.0f * DT_S / (PRM.tau_ref_s + DT_S);
    assert(NEAR(pi.rm, first, 1e-3f) && NEAR(pi.e, first, 1e-3f));
    // Despues de 5 tau, rm esta en la referencia.
    for (int i = 0; i < 75; i++) speed_pi_step(&pi, &PRM, &CURVE, 50, 0, DT_S);
    assert(NEAR(pi.rm, 50, 0.5f));

    // Si el motor ya giraba (p. ej. se reactiva el lazo andando), el modelo
    // arranca desde lo medido.
    speed_pi_reset(&pi);
    speed_pi_step(&pi, &PRM, &CURVE, 90, 88, DT_S);
    assert(pi.rm > 88 && pi.rm < 90);
}

// ---- Limites y sentido ----

static void test_limits(void)
{
    speed_pi_params_t prm = PRM;
    prm.tau_ref_s = 0.0f;
    speed_pi_t pi = {0};

    // Gira mucho mas rapido que lo pedido: el duty baja a 0, nunca negativo.
    for (int i = 0; i < 200; i++) {
        float d = speed_pi_step(&pi, &prm, &CURVE, 60, 400, DT_S);
        assert(d >= 0.0f && d <= prm.duty_max);
    }
    assert(pi.saturated);

    // Para atras, idem con el signo: nunca positivo.
    speed_pi_reset(&pi);
    for (int i = 0; i < 200; i++) {
        float d = speed_pi_step(&pi, &prm, &CURVE, -60, -400, DT_S);
        assert(d <= 0.0f && d >= -prm.duty_max);
    }

    // Arrastrado para atras con la referencia para adelante: el medido en el
    // sentido pedido es negativo y el PI empuja mas que la curva.
    speed_pi_reset(&pi);
    float d = speed_pi_step(&pi, &prm, &CURVE, 60, -30, DT_S);
    assert(d > curve_duty_from_rpm(&CURVE, 60));

    // Lejos de la referencia y sin poder saturar el duty (duty_max alto), el
    // integrador igual se queda en +-i_max.
    prm.i_max = 5.0f;
    prm.duty_max = 1000.0f;
    speed_pi_reset(&pi);
    for (int i = 0; i < 500; i++) speed_pi_step(&pi, &prm, &CURVE, 60, 0, DT_S);
    assert(NEAR(pi.i, 5.0f, 1e-3f));
    speed_pi_reset(&pi);
    for (int i = 0; i < 500; i++) speed_pi_step(&pi, &prm, &CURVE, 60, 300, DT_S);
    assert(NEAR(pi.i, -5.0f, 1e-3f));
}

// ---- Reset del integrador ----

static void test_reset(void)
{
    speed_pi_params_t prm = PRM;
    prm.tau_ref_s = 0.0f;
    speed_pi_t pi = {0};
    for (int i = 0; i < 50; i++) speed_pi_step(&pi, &prm, &CURVE, 90, 80, DT_S);
    assert(pi.i > 0.0f);

    // Referencia 0 (parado o pausa al invertir): duty 0 e integrador a 0.
    assert(speed_pi_step(&pi, &prm, &CURVE, 0, 80, DT_S) == 0.0f);
    assert(pi.i == 0.0f && pi.dir == 0);

    // Cambio de sentido sin pasar por 0: tambien.
    for (int i = 0; i < 50; i++) speed_pi_step(&pi, &prm, &CURVE, 90, 80, DT_S);
    assert(pi.i > 0.0f);
    speed_pi_step(&pi, &prm, &CURVE, -90, 0, DT_S);
    assert(pi.dir == -1 && fabsf(pi.i) < prm.ki * 90 * DT_S + 1e-3f);
}

// ---- Lazo cerrado contra la planta simulada ----

static void test_steady_state(void)
{
    const float gains[] = { 0.8f, 1.0f, 1.2f };
    for (int g = 0; g < 3; g++) {
        sim_t s;
        // A lazo abierto, una curva 20 % corrida deja un error grande.
        sim_init(&s, gains[g], 0.15f);
        for (int t = 0; t < 3000; t += DT_MS) sim_step(&s, 90, NULL);
        float open_err = fabsf(s.plant.w - 90);
        if (gains[g] != 1.0f) assert(open_err > 10.0f);

        // A lazo cerrado, error en regimen nulo.
        sim_init(&s, gains[g], 0.15f);
        for (int t = 0; t < 3000; t += DT_MS) sim_step(&s, 90, &PRM);
        assert(NEAR(s.plant.w, 90, 0.5f));
        // El integrador sostiene lo que le falta (o sobra) a la curva.
        if (gains[g] < 1.0f) assert(s.pi.i > 1.0f);
        if (gains[g] > 1.0f) assert(s.pi.i < -1.0f);

        // Y sigue un cambio de setpoint, tambien para atras.
        for (int t = 0; t < 3000; t += DT_MS) sim_step(&s, -70, &PRM);
        assert(NEAR(s.plant.w, -70, 0.5f));
    }
}

static void test_overshoot(void)
{
    // Con el modelo de referencia, terminar la rampa no deja sobrepico
    // apreciable aunque la curva este corrida.
    const float gains[] = { 0.8f, 1.0f, 1.2f };
    for (int g = 0; g < 3; g++) {
        sim_t s;
        sim_init(&s, gains[g], 0.15f);
        assert(run_overshoot(&s, 90, &PRM, 3000) < 2.0f);
    }

    // Sin el modelo, el PI integra el retraso del motor durante la rampa y se
    // pasa, aun con la curva perfecta (por eso esta el modelo).
    speed_pi_params_t no_model = PRM;
    no_model.tau_ref_s = 0.0f;
    sim_t s;
    sim_init(&s, 1.0f, 0.15f);
    assert(run_overshoot(&s, 90, &no_model, 3000) > 5.0f);

    // Con la tau real distinta de la del modelo sigue andando, peor.
    sim_init(&s, 1.0f, 0.08f);
    assert(run_overshoot(&s, 90, &PRM, 3000) < 2.0f);
    sim_init(&s, 1.0f, 0.30f);
    float over = run_overshoot(&s, 90, &PRM, 3000);
    assert(over < 10.0f);
    assert(NEAR(s.plant.w, 90, 0.5f));
}

static void test_antiwindup(void)
{
    // Motor 20 % mas debil: no llega a 128 RPM ni con 100 % (da ~102).
    sim_t s;
    sim_init(&s, 0.8f, 0.15f);
    float i_at_sat = NAN;
    int sat_steps = 0;
    for (int t = 0; t < 2000; t += DT_MS) {
        sim_step(&s, 128, &PRM);
        assert(s.pi.i <= PRM.i_max);
        // Durante la rampa integra (la planta va atras). Una vez recortado el
        // duty, con el error empujando para arriba, ya no: el integrador no se
        // sigue cargando mientras pide lo imposible.
        if (s.pi.saturated) {
            if (isnan(i_at_sat)) i_at_sat = s.pi.i;
            assert(s.pi.i <= i_at_sat + 1e-4f);
            sat_steps++;
        }
    }
    assert(NEAR(s.duty, 100, 1e-3f) && s.pi.saturated);
    assert(sat_steps > 100);   // estuvo saturado mas de 1 s

    // Al bajar a algo alcanzable, llega rapido y sin pasarse para abajo.
    float min_w = 1e9f;
    for (int t = 0; t < 1500; t += DT_MS) {
        sim_step(&s, 70, &PRM);
        if (fabsf(s.out.rpm_ref - 70) < 0.01f && s.plant.w < min_w) {
            min_w = s.plant.w;
        }
    }
    assert(NEAR(s.plant.w, 70, 1.0f));
    assert(min_w > 70 - 3.0f);
}

static void test_reversal(void)
{
    // Invertir con el lazo cerrado: el PI nunca empuja contra el sentido de
    // la referencia (la inversion la maneja la rampa).
    sim_t s;
    sim_init(&s, 1.0f, 0.15f);
    for (int t = 0; t < 2000; t += DT_MS) sim_step(&s, 90, &PRM);
    for (int t = 0; t < 4000; t += DT_MS) {
        sim_step(&s, -90, &PRM);
        assert(s.duty * s.out.rpm_ref >= 0.0f);
        if (s.out.rpm_ref == 0.0f) assert(s.duty == 0.0f && s.pi.i == 0.0f);
    }
    assert(NEAR(s.plant.w, -90, 0.5f));
}

// ---- Cuando se cierra el lazo ----

static speed_loop_state_t gate(speed_loop_gate_t *g, bool req, bool a, bool b,
                               uint32_t now)
{
    const bool ok[2] = { a, b };
    return speed_loop_gate_update(g, req, ok, 2, now);
}

static void test_gate_startup(void)
{
    speed_loop_gate_t g;
    speed_loop_gate_init(&g);
    assert(g.state == SPEED_LOOP_OPEN);

    // Sin pedirlo, nunca se cierra.
    for (uint32_t t = 0; t < 5000; t += DT_MS) {
        assert(gate(&g, false, true, true, t) == SPEED_LOOP_OPEN);
    }

    // Pedido desde el arranque: espera SPEED_REENTER_MS con los dos sanos.
    speed_loop_gate_init(&g);
    const uint32_t t0 = 1000;
    for (uint32_t t = t0; t < t0 + SPEED_REENTER_MS; t += DT_MS) {
        assert(gate(&g, true, true, true, t) == SPEED_LOOP_OPEN_FAULT);
    }
    assert(gate(&g, true, true, true, t0 + SPEED_REENTER_MS) ==
           SPEED_LOOP_CLOSED);

    // Pedido, con un encoder caido desde el arranque: abierto por falla.
    speed_loop_gate_init(&g);
    for (uint32_t t = 0; t < 5000; t += DT_MS) {
        assert(gate(&g, true, true, false, t) == SPEED_LOOP_OPEN_FAULT);
    }
    // Y si no se pide, abierto a secas (no es una falla del lazo).
    assert(gate(&g, false, true, false, 5000) == SPEED_LOOP_OPEN);
}

static void test_gate_fault(void)
{
    speed_loop_gate_t g;
    speed_loop_gate_init(&g);
    uint32_t t = 0;
    for (; t <= SPEED_REENTER_MS; t += DT_MS) gate(&g, true, true, true, t);
    assert(g.state == SPEED_LOOP_CLOSED);

    // Falla cualquiera de los dos: se abre en ese mismo ciclo (para los dos
    // motores: hay un solo estado).
    assert(gate(&g, true, false, true, t) == SPEED_LOOP_OPEN_FAULT);
    t += DT_MS;
    // Vuelve enseguida, pero tiene que estar sano SPEED_REENTER_MS de nuevo.
    uint32_t back = t;
    for (; t < back + SPEED_REENTER_MS; t += DT_MS) {
        assert(gate(&g, true, true, true, t) == SPEED_LOOP_OPEN_FAULT);
    }
    assert(gate(&g, true, true, true, t) == SPEED_LOOP_CLOSED);

    // El otro encoder, igual.
    t += DT_MS;
    assert(gate(&g, true, true, false, t) == SPEED_LOOP_OPEN_FAULT);

    // Un encoder que falla a ratos (cada 300 ms, menos que SPEED_REENTER_MS)
    // no deja que el lazo se cierre.
    speed_loop_gate_init(&g);
    for (t = 0; t < 10000; t += DT_MS) {
        bool b_ok = (t % 300) != 0;
        assert(gate(&g, true, true, b_ok, t) != SPEED_LOOP_CLOSED);
    }
}

static void test_gate_request(void)
{
    speed_loop_gate_t g;
    speed_loop_gate_init(&g);
    uint32_t t = 0;
    // Sanos desde hace rato, sin pedirlo.
    for (; t < 3000; t += DT_MS) gate(&g, false, true, true, t);
    assert(g.state == SPEED_LOOP_OPEN);

    // Se pide (p. ej. la maquina de estados entra en un modo con lazo): se
    // cierra enseguida, porque los encoders ya venian sanos.
    assert(gate(&g, true, true, true, t) == SPEED_LOOP_CLOSED);
    // Se deja de pedir: abierto en el mismo ciclo.
    t += DT_MS;
    assert(gate(&g, false, true, true, t) == SPEED_LOOP_OPEN);
    t += DT_MS;
    assert(gate(&g, true, true, true, t) == SPEED_LOOP_CLOSED);

    // Una falla mientras no se pide igual cuenta: al pedirlo despues, espera.
    t += DT_MS;
    gate(&g, false, false, true, t);
    t += DT_MS;
    assert(gate(&g, true, true, true, t) == SPEED_LOOP_OPEN_FAULT);
}

static void test_gate_wraparound(void)
{
    // El reloj de ms en 32 bits da la vuelta cada ~49 dias.
    speed_loop_gate_t g;
    speed_loop_gate_init(&g);
    uint32_t t0 = UINT32_MAX - 200;
    gate(&g, true, true, true, t0);
    assert(gate(&g, true, true, true, t0 + SPEED_REENTER_MS - 10) ==
           SPEED_LOOP_OPEN_FAULT);
    assert(gate(&g, true, true, true, t0 + SPEED_REENTER_MS) ==
           SPEED_LOOP_CLOSED);
}

static void test_gate_names(void)
{
    assert(strcmp(speed_loop_state_name(SPEED_LOOP_OPEN), "abierto") == 0);
    assert(strcmp(speed_loop_state_name(SPEED_LOOP_CLOSED), "cerrado") == 0);
    assert(strcmp(speed_loop_state_name(SPEED_LOOP_OPEN_FAULT),
                  "abierto_falla") == 0);
}

// ---- Que duty aplicar (lo que hace la task de control en cada motor) ----

// Un periodo como en motor_task: rampa, seleccion de duty segun el gate, planta.
static speed_loop_state_t sim_step_gate(sim_t *s, motor_mode_t mode,
                                        float target, speed_loop_state_t gate)
{
    motor_channel_command(&s->ch, mode, target, s->now);
    s->now += DT_MS;
    s->out = motor_channel_step(&s->ch, s->now, DT_MS);
    speed_loop_state_t loop;
    s->duty = speed_ctrl_duty(&s->pi, &PRM, &CURVE, gate, s->ch.mode, &s->out,
                              s->plant.meas, DT_S, &loop);
    plant_step(&s->plant, s->duty);
    return loop;
}

// Con el lazo abierto (por configuracion o por falla), el duty es exactamente
// el de lazo abierto de siempre, en cualquier situacion.
static void test_select_open_is_unchanged(void)
{
    const speed_loop_state_t gates[] = { SPEED_LOOP_OPEN, SPEED_LOOP_OPEN_FAULT };
    for (int k = 0; k < 2; k++) {
        sim_t s;
        sim_init(&s, 0.8f, 0.15f);
        struct { motor_mode_t mode; float target; int ms; } seq[] = {
            { MOTOR_MODE_RPM, 90, 2000 }, { MOTOR_MODE_RPM, -70, 2000 },
            { MOTOR_MODE_DUTY, 85, 1000 }, { MOTOR_MODE_RPM, 0, 1000 },
        };
        for (int j = 0; j < 4; j++) {
            for (int t = 0; t < seq[j].ms; t += DT_MS) {
                speed_loop_state_t loop =
                    sim_step_gate(&s, seq[j].mode, seq[j].target, gates[k]);
                assert(s.duty == s.out.duty_pct);
                assert(loop == gates[k]);
                assert(s.pi.i == 0.0f);
            }
        }
    }
}

static void test_select_closed(void)
{
    // Lazo cerrado y modo rpm: actua el PI (corrige la curva corrida).
    sim_t s;
    sim_init(&s, 0.8f, 0.15f);
    for (int t = 0; t < 3000; t += DT_MS) {
        assert(sim_step_gate(&s, MOTOR_MODE_RPM, 90, SPEED_LOOP_CLOSED) ==
               SPEED_LOOP_CLOSED);
    }
    assert(NEAR(s.plant.w, 90, 0.5f) && s.duty > s.out.duty_pct);

    // Lazo cerrado pero modo duty (joystick, motores.sh duty): pasa el duty
    // tal cual, y ese motor figura abierto.
    for (int t = 0; t < 1000; t += DT_MS) {
        assert(sim_step_gate(&s, MOTOR_MODE_DUTY, 80, SPEED_LOOP_CLOSED) ==
               SPEED_LOOP_OPEN);
        assert(s.duty == s.out.duty_pct && s.pi.i == 0.0f);
    }
}

static void test_select_transitions(void)
{
    // Abierto -> cerrado andando: sin salto. El primer duty con el lazo
    // cerrado es casi el de la curva (integrador en 0, modelo desde lo medido).
    sim_t s;
    sim_init(&s, 0.8f, 0.15f);
    for (int t = 0; t < 2000; t += DT_MS) {
        sim_step_gate(&s, MOTOR_MODE_RPM, 90, SPEED_LOOP_OPEN);
    }
    float w_open = s.plant.w;
    assert(w_open < 80);                       // la curva corrida no llega
    sim_step_gate(&s, MOTOR_MODE_RPM, 90, SPEED_LOOP_CLOSED);
    assert(fabsf(s.duty - s.out.duty_pct) < 1.0f);
    for (int t = 0; t < 3000; t += DT_MS) {
        sim_step_gate(&s, MOTOR_MODE_RPM, 90, SPEED_LOOP_CLOSED);
    }
    assert(NEAR(s.plant.w, 90, 0.5f) && s.pi.i > 1.0f);

    // Cerrado -> abierto (falla de un encoder): en ese mismo ciclo vuelve al
    // duty de la curva y el integrador se descarta.
    speed_loop_state_t loop =
        sim_step_gate(&s, MOTOR_MODE_RPM, 90, SPEED_LOOP_OPEN_FAULT);
    assert(loop == SPEED_LOOP_OPEN_FAULT);
    assert(s.duty == s.out.duty_pct && s.pi.i == 0.0f);
    for (int t = 0; t < 2000; t += DT_MS) {
        sim_step_gate(&s, MOTOR_MODE_RPM, 90, SPEED_LOOP_OPEN_FAULT);
    }
    assert(NEAR(s.plant.w, w_open, 0.5f));     // vuelve al error de la curva
}

int main(void)
{
    test_one_step();
    test_reference();
    test_limits();
    test_reset();
    test_steady_state();
    test_overshoot();
    test_antiwindup();
    test_reversal();
    test_gate_startup();
    test_gate_fault();
    test_gate_request();
    test_gate_wraparound();
    test_gate_names();
    test_select_open_is_unchanged();
    test_select_closed();
    test_select_transitions();
    puts("speed_ctrl: OK");
    return 0;
}
