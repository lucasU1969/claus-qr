#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "nav_logic.h"

#define PI_F  3.14159265f

static bool cerca(float a, float b, float tol)
{
    return fabsf(a - b) <= tol;
}

static nav_entrada_t entrada(float t, float psi, float odo, float dl, float df)
{
    return (nav_entrada_t){ t, psi, odo, dl, df, true, true };
}

// --------------------------------------------- un mundo chico para lazo cerrado
//
// Lago circular de radio R_LAGO con una isla circular de radio R_ISLA en el
// centro. Uniciclo ideal; cada sonar es un rayo, y se alternan cada 60 ms
// como en el firmware. El navegador corre cada 50 ms.

#define R_LAGO  8.0f
#define R_ISLA  2.0f

typedef struct {
    float x, y, psi, odo, t;
    int   ms;               // reloj entero: t = ms / 1000
    float dl, df;
    bool  dln, dfn;
    float giro_isla;        // angulo recorrido alrededor del centro (rad)
    float d_min;            // lo mas cerca que estuvo de algo
} mundo_t;

// Distancia del rayo desde (x, y) en direccion a hasta el primer objeto.
static float rayo(float x, float y, float a)
{
    const float ux = cosf(a), uy = sinf(a);
    const float b = x * ux + y * uy, c = x * x + y * y;
    float d = INFINITY;
    // isla: |p + t u| = R_ISLA con t > 0, la primera raiz
    float h = b * b - (c - R_ISLA * R_ISLA);
    if (h >= 0) {
        float t = -b - sqrtf(h);
        if (t > 0) d = t;
    }
    // lago: desde adentro, la raiz positiva
    h = b * b - (c - R_LAGO * R_LAGO);
    float t = -b + sqrtf(h);
    if (t < d) d = t;
    return d > 4.0f ? INFINITY : d;
}

static float dist_min(const mundo_t *m)
{
    float r = sqrtf(m->x * m->x + m->y * m->y);
    return fminf(r - R_ISLA, R_LAGO - r);
}

// Corre el navegador hasta t_fin (o hasta que pare por una falla).
static void correr(nav_t *n, mundo_t *m, float t_fin)
{
    const float dt = 0.01f;
    nav_salida_t cmd = { 0, 0 };
    while (m->t < t_fin && n->falla == NAV_FALLA_NINGUNA) {
        const int ms = m->ms;
        if (ms % 120 == 0) { m->dl = rayo(m->x, m->y, m->psi + PI_F / 2); m->dln = true; }
        if (ms % 120 == 60) { m->df = rayo(m->x, m->y, m->psi); m->dfn = true; }
        if (ms % 50 == 0) {
            nav_entrada_t in = { m->t, m->psi, m->odo, m->dl, m->df, m->dln, m->dfn };
            cmd = nav_paso(n, &in);
            m->dln = m->dfn = false;
            assert(isfinite(cmd.v) && isfinite(cmd.w));
            assert(cmd.v >= 0 && cmd.v <= 0.31f && fabsf(cmd.w) <= 1.0f);
        }
        float a0 = atan2f(m->y, m->x);
        m->x += cmd.v * cosf(m->psi) * dt;
        m->y += cmd.v * sinf(m->psi) * dt;
        m->psi += cmd.w * dt;
        m->odo += cmd.v * dt;
        float da = atan2f(m->y, m->x) - a0;
        if (da > PI_F) da -= 2 * PI_F;
        if (da < -PI_F) da += 2 * PI_F;
        m->giro_isla += da;
        m->d_min = fminf(m->d_min, dist_min(m));
        m->ms += 10;
        m->t = m->ms / 1000.0f;
    }
}

static mundo_t mundo(float x, float y, float psi)
{
    return (mundo_t){ .x = x, .y = y, .psi = psi, .dl = INFINITY,
                      .df = INFINITY, .d_min = INFINITY };
}

// ------------------------------------------------------------------ tests

// El rumbo a lo largo de la referencia, reconstruido de MAPA_DPSI: el
// arranque de la referencia es una recta, asi que psi = 0 en la primera
// ventana y psi[i] = dpsi[i] + psi[i - W].
static float s_psi_ref[MAPA_N];

static void armar_ref(void)
{
    const int w = (int)lroundf(MAPA_W_M / MAPA_RES_M);
    for (int i = 0; i < MAPA_N; i++) {
        s_psi_ref[i] = i < w ? 0.0f : MAPA_DPSI[i] + s_psi_ref[i - w];
    }
    assert(cerca(s_psi_ref[MAPA_N - 1], MAPA_GIRO_TOTAL, 0.1f));
}

static float psi_ref(float s)
{
    float vueltas = floorf(s / MAPA_PERIMETRO_M);
    float r = s - vueltas * MAPA_PERIMETRO_M;
    int i = (int)(r / MAPA_RES_M);
    float f = r / MAPA_RES_M - i;
    float a = s_psi_ref[i % MAPA_N];
    float b = s_psi_ref[(i + 1) % MAPA_N] + (i + 1 >= MAPA_N ? MAPA_GIRO_TOTAL : 0);
    return a + f * (b - a) + vueltas * MAPA_GIRO_TOTAL;
}

static float dist_circular(float a, float b)
{
    float d = fmodf(a - b + 1.5f * MAPA_PERIMETRO_M, MAPA_PERIMETRO_M);
    return fabsf(d - MAPA_PERIMETRO_M / 2);
}

static void test_localizador(void)
{
    static nav_loc_t l;
    float s, conf;

    // Sin datos: uniforme, sin ajuste.
    nav_loc_reset(&l);
    nav_loc_estimacion(&l, &s, &conf);
    assert(l.ajuste < 0 && conf < 0.05f);

    // Recorriendo la pared desde varios puntos, con la odometria un 5 %
    // larga: en 25 m sabe donde esta (salvo tramos sin forma, como las
    // rectas, donde no puede) y la firma encaja.
    unsigned bien = 0;
    for (int k = 0; k < 12; k++) {
        const float s0 = k * MAPA_PERIMETRO_M / 12;
        nav_loc_reset(&l);
        float odo = 0;
        for (float d = 0; d <= 25.0f; d += 0.05f) {
            odo = 1.05f * d;
            nav_loc_actualizar(&l, odo, psi_ref(s0 + d) + 1.0f);  // rumbo con offset
        }
        nav_loc_estimacion(&l, &s, &conf);
        assert(l.ajuste > 0.5f);
        assert(cerca(l.recorrido, odo, 0.3f));
        if (conf > 0.95f) {
            // con la odometria larga, s queda un poco corrido
            assert(dist_circular(s, fmodf(s0 + 25.0f, MAPA_PERIMETRO_M)) < 1.0f);
            bien++;
        }
    }
    assert(bien >= 8);

    // Alrededor de una isla (giro antihorario constante) la firma no encaja.
    nav_loc_reset(&l);
    for (float d = 0; d <= 25.0f; d += 0.05f) nav_loc_actualizar(&l, d, d / 2.7f);
    assert(l.ajuste >= 0 && l.ajuste < 0.2f);

    // Quieto (odometria constante) no avanza ni mide.
    nav_loc_reset(&l);
    for (int i = 0; i < 1000; i++) nav_loc_actualizar(&l, 3.0f, 0.1f * i);
    assert(l.recorrido == 0 && l.ajuste < 0);
}

static void test_giro_busqueda(void)
{
    static nav_t n;
    nav_init(&n);
    assert(n.fase == NAV_GIRO_BUSQUEDA && nav_vueltas(&n) == 0);

    // Gira en el lugar a babor; anota lo mas cercano adelante y despues de
    // una vuelta apunta hacia eso.
    float t = 0, psi = 0.3f;
    nav_salida_t o = { 0 };
    while (n.fase == NAV_GIRO_BUSQUEDA) {
        float rel = fmodf(psi - 0.3f, 2 * PI_F);
        float df = (rel > 2.0f && rel < 2.2f) ? 1.8f : INFINITY;
        nav_entrada_t in = entrada(t, psi, 0, INFINITY, df);
        o = nav_paso(&n, &in);
        assert(o.v == 0 && o.w > 0);
        psi += o.w * 0.05f;
        t += 0.05f;
        assert(t < 20);
    }
    assert(n.fase == NAV_APUNTAR);
    assert(psi - 0.3f >= 2 * PI_F && psi - 0.3f < 2 * PI_F + 0.1f);  // una vuelta
    assert(n.hay_barrido && n.barrido_d == 1.8f);
    // el objetivo es el mismo rumbo, una vuelta mas adelante
    assert(cerca(fmodf(n.psi_obj - 0.3f, 2 * PI_F), 2.1f, 0.1f));

    while (n.fase == NAV_APUNTAR) {
        nav_entrada_t in = entrada(t, psi, 0, INFINITY, INFINITY);
        o = nav_paso(&n, &in);
        psi += o.w * 0.05f;
        t += 0.05f;
        assert(t < 40);
    }
    assert(n.fase == NAV_AVANZAR);
    assert(cerca(fmodf(psi - 0.3f, 2 * PI_F), 2.1f, 0.15f));
}

// Solo cuentan las mediciones nuevas: la misma lectura repetida no dispara.
static void test_mediciones_nuevas(void)
{
    static nav_t n;
    nav_init(&n);
    n.fase = NAV_AVANZAR;
    float t = 0;
    nav_entrada_t in = entrada(t, 0, 0, INFINITY, 0.8f);
    nav_paso(&n, &in);                       // una nueva cerca adelante
    in.df_nueva = false;
    for (int i = 0; i < 10; i++) {           // repetida: no cuenta
        in.t_s = (t += 0.05f);
        nav_paso(&n, &in);
        assert(n.fase == NAV_AVANZAR);
    }
    in.df_nueva = true;
    in.t_s = (t += 0.05f);
    nav_paso(&n, &in);                       // la segunda nueva: alinear
    assert(n.fase == NAV_ALINEAR);

    // Algo a la izquierda: tres mediciones nuevas para empezar a seguir.
    nav_init(&n);
    n.fase = NAV_AVANZAR;
    in = entrada(0, 0, 0, 0.7f, INFINITY);
    for (int i = 0; i < 10; i++) {
        in.t_s = 0.05f * i;
        in.dl_nueva = i % 4 == 0;            // nuevas en 0, 4 y 8
        nav_paso(&n, &in);
        assert((n.fase == NAV_SEGUIR) == (i >= 8));
    }
}

static void test_fallas(void)
{
    static nav_t n;

    // Sin encontrar nada: falla a los NAV_FALLA_BUSQUEDA_S, no antes.
    nav_init(&n);
    float t = 0, psi = 0;
    for (; n.falla == NAV_FALLA_NINGUNA; t += 0.05f) {
        nav_entrada_t in = entrada(t, psi, 0, INFINITY, INFINITY);
        nav_paso(&n, &in);
        psi += 0.04f;                        // sigue girando y buscando
        assert(t < NAV_FALLA_BUSQUEDA_S + 1);
    }
    assert(n.falla == NAV_FALLA_SIN_HALLAZGO);
    assert(t > NAV_FALLA_BUSQUEDA_S - 0.1f);
    // Con la falla, quieto.
    nav_entrada_t in = entrada(t, psi, 0, INFINITY, INFINITY);
    nav_salida_t o = nav_paso(&n, &in);
    assert(o.v == 0 && o.w == 0);

    // Algo pegado adelante: falla a los NAV_BLOQUEO_S, y una medicion
    // lejos en el medio vuelve a contar desde cero.
    nav_init(&n);
    n.fase = NAV_SEGUIR;
    for (t = 0; t < NAV_BLOQUEO_S - 1; t += 0.05f) {
        in = entrada(t, 0, 0, 0.7f, 0.3f);
        nav_paso(&n, &in);
    }
    in = entrada(t, 0, 0, 0.7f, 2.0f);
    nav_paso(&n, &in);
    float t0 = t;
    for (; n.falla == NAV_FALLA_NINGUNA; t += 0.05f) {
        in = entrada(t, 0, 0, 0.7f, 0.3f);
        nav_paso(&n, &in);
        assert(t < t0 + NAV_BLOQUEO_S + 1);
    }
    assert(n.falla == NAV_FALLA_BLOQUEADO && t - t0 > NAV_BLOQUEO_S);

    // Busquedas seguidas sin exito: ALINEAR da una vuelta entera sin dejar
    // nada a la izquierda, y reinicia.
    nav_init(&n);
    t = 0; psi = 0;
    unsigned reinicios = 0;
    for (int k = 0; k < 10 && n.falla == NAV_FALLA_NINGUNA; k++) {
        n.fase = NAV_ALINEAR;
        n.al_empezo = false;
        while (n.fase == NAV_ALINEAR) {
            in = entrada(t, psi, 0, INFINITY, 0.8f);
            o = nav_paso(&n, &in);
            psi += o.w * 0.05f;
            t += 0.05f;
        }
        reinicios++;
    }
    assert(n.falla == NAV_FALLA_BUSQUEDAS);
    assert(reinicios == NAV_FALLA_N_BUSQUEDAS);
    assert(nav_falla_name(n.falla)[0] != '?');
}

// Arrancando cerca de la isla: la engancha, la reconoce por la curvatura y
// cuenta las vueltas sin chocar.
static void test_isla(void)
{
    static nav_t n;
    nav_init(&n);
    mundo_t m = mundo(3.5f, 0.0f, 1.0f);
    correr(&n, &m, 30.0f);
    assert(n.falla == NAV_FALLA_NINGUNA);
    while (n.fase != NAV_VUELTAS && m.t < 90) correr(&n, &m, m.t + 1);
    assert(n.fase == NAV_VUELTAS);
    assert(nav_vueltas(&n) == 0);
    const float giro0 = m.giro_isla;

    correr(&n, &m, m.t + 150.0f);
    assert(n.falla == NAV_FALLA_NINGUNA && n.fase == NAV_VUELTAS);
    assert(n.descartes == 0);
    assert(m.d_min > 0.2f);
    // las vueltas del navegador son las que dio alrededor del centro
    float geo = (m.giro_isla - giro0) / (2 * PI_F);
    assert(geo > 2.0f);
    assert(fabsf((float)nav_vueltas(&n) - geo) < 1.0f);
    assert(nav_giro_vuelta(&n, m.psi) >= 0 && nav_giro_vuelta(&n, m.psi) < 2 * PI_F);

    // Si de golpe va derecho siguiendo algo (era una pared, o un barco), lo
    // descarta cuando en los ultimos 8 m giro menos de 60 grados (antes de
    // los 8 m de recta: la ventana todavia tiene un pedazo de isla), vuelve
    // a localizar y las vueltas se conservan.
    const unsigned v = nav_vueltas(&n);
    float t = m.t, odo = m.odo, psi = m.psi;
    for (int i = 0; i < 600 && n.fase == NAV_VUELTAS; i++) {
        t += 0.05f; odo += 0.015f;
        nav_entrada_t in = entrada(t, psi, odo, 0.7f, INFINITY);
        nav_paso(&n, &in);
    }
    assert(n.fase == NAV_LOCALIZAR && n.descartes == 1);
    assert(odo - m.odo > 2.0f && odo - m.odo < 8.1f);
    assert(nav_vueltas(&n) == v && nav_giro_vuelta(&n, psi) == 0);
}

// Arrancando contra la pared del lago: la sigue y no la toma por la isla.
static void test_pared(void)
{
    static nav_t n;
    nav_init(&n);
    mundo_t m = mundo(6.8f, 0.0f, 0.0f);
    bool localizo = false;
    while (m.t < 60.0f) {
        correr(&n, &m, m.t + 0.5f);
        assert(n.fase != NAV_VUELTAS);
        if (n.fase == NAV_LOCALIZAR) localizo = true;
    }
    assert(localizo && n.falla == NAV_FALLA_NINGUNA && m.d_min > 0.2f);
}

static void test_nombres(void)
{
    for (int f = 0; f < NAV_N_FASES; f++) {
        const char *s = nav_fase_name((nav_fase_t)f);
        assert(s && s[0] != '?');
        for (int g = 0; g < f; g++) assert(strcmp(s, nav_fase_name((nav_fase_t)g)));
    }
    assert(nav_fase_name(NAV_N_FASES)[0] == '?');
    assert(nav_falla_name((nav_falla_t)99)[0] == '?');
}

static void test_ctrl(void)
{
    nav_ctrl_t c;
    float a, b;
    nav_ctrl_init(&c);

    // Parado: cero, y el integrador se borra.
    c.i = 50;
    nav_salida_t cmd = { 0, 0 };
    nav_ctrl_rpm(&c, &cmd, 0.3f, 0.05f, &a, &b);
    assert(a == 0 && b == 0 && c.i == 0);

    // Solo avance, sin error de giro: los dos iguales.
    cmd = (nav_salida_t){ 0.2f, 0 };
    nav_ctrl_rpm(&c, &cmd, 0, 0.05f, &a, &b);
    assert(cerca(a, 0.2f * NAV_RPM_POR_MPS, 1e-3f) && a == b);

    // Giro a babor: el derecho (B) empuja mas; en el lugar, opuestos.
    nav_ctrl_init(&c);
    cmd = (nav_salida_t){ 0, 0.5f };
    nav_ctrl_rpm(&c, &cmd, 0.5f, 0.05f, &a, &b);
    assert(cerca(b, 0.5f * NAV_RPM_POR_RADPS / 2, 1e-3f) && cerca(a, -b, 1e-3f));

    // Gira menos de lo pedido: el PI agrega diferencia, y crece con el tiempo.
    nav_ctrl_init(&c);
    cmd = (nav_salida_t){ 0.2f, 0.5f };
    nav_ctrl_rpm(&c, &cmd, 0.5f, 0.05f, &a, &b);
    const float dif0 = b - a;
    nav_ctrl_rpm(&c, &cmd, 0.2f, 0.05f, &a, &b);
    const float dif1 = b - a;
    nav_ctrl_rpm(&c, &cmd, 0.2f, 0.05f, &a, &b);
    assert(dif1 > dif0 && b - a > dif1);

    // El integrador tiene tope.
    for (int i = 0; i < 10000; i++) nav_ctrl_rpm(&c, &cmd, -1.0f, 0.05f, &a, &b);
    assert(cerca(c.i, NAV_I_GIRO_MAX, 1e-3f));

    // Saturado: ninguno pasa NAV_RPM_MAX y se conserva la proporcion.
    nav_ctrl_init(&c);
    cmd = (nav_salida_t){ 1.0f, 1.0f };
    nav_ctrl_rpm(&c, &cmd, 1.0f, 0.05f, &a, &b);
    assert(fabsf(a) <= NAV_RPM_MAX + 1e-3f && fabsf(b) <= NAV_RPM_MAX + 1e-3f);
    assert(cerca(fmaxf(fabsf(a), fabsf(b)), NAV_RPM_MAX, 1e-3f));
    const float base = NAV_RPM_POR_MPS, dif = NAV_RPM_POR_RADPS;
    assert(cerca(a / b, (base - dif / 2) / (base + dif / 2), 1e-4f));
}

int main(void)
{
    armar_ref();
    test_localizador();
    test_giro_busqueda();
    test_mediciones_nuevas();
    test_fallas();
    test_isla();
    test_pared();
    test_nombres();
    test_ctrl();
    printf("nav_logic: OK\n");
    return 0;
}
