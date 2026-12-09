#include "nav_logic.h"
#include "config.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define PI_F      ((float)M_PI)
#define DOS_PI    (2.0f * PI_F)
#define GRADOS(g) ((g) * PI_F / 180.0f)

// Constantes del algoritmo, las del simulador con el que se valido (ver
// "Validacion" en FSM.md). Las que hay que ajustar en el lago estan en
// config.h.
#define D_REF          MAPA_D_REF_M   // distancia al objeto seguido (m)
#define FRENTE_MIN     1.0f           // algo adelante mas cerca: esquivar
#define FRENTE_PARAR   0.5f           // ... y mas cerca que esto, sin avanzar
#define IZQ_PERDIDO    2.5f           // mas lejos que esto: no hay nada
#define PERDIDO_ESPERA 0.4f           // s siguiendo derecho antes de buscar
#define PERDIDO_MAX    8.0f           // s sin nada a la izquierda: reiniciar
#define BARRIDO_MAX    3.5f           // en el giro, lo mas lejos que se anota

#define LOC_PASO       0.25f          // m entre actualizaciones del filtro
#define LOC_SIGMA      GRADOS(12.0f)  // error del giro medido en MAPA_W_M
#define LOC_GAMMA      0.5f           // las mediciones se solapan: pesan menos
#define LOC_KER_MAX    64

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static float wrapf(float a)
{
    a = fmodf(a + PI_F, DOS_PI);
    if (a < 0) a += DOS_PI;
    return a - PI_F;
}

// ------------------------------------------------------------- historial

static void hist_init(nav_hist_t *h, float paso)
{
    memset(h, 0, sizeof *h);
    h->paso = paso;
}

static unsigned hist_idx(const nav_hist_t *h, unsigned i)
{
    return (h->inicio + i) % NAV_HIST_CAP;
}

static void hist_push(nav_hist_t *h, float odo, float val)
{
    if (h->n > 0 && odo - h->odo[hist_idx(h, h->n - 1)] < h->paso) return;
    if (h->n == NAV_HIST_CAP) {
        h->inicio = (h->inicio + 1) % NAV_HIST_CAP;
        h->n--;
    }
    unsigned k = hist_idx(h, h->n++);
    h->odo[k] = odo;
    h->val[k] = val;
}

// Saca los puntos con odometria menor que odo_min.
static void hist_recortar(nav_hist_t *h, float odo_min)
{
    while (h->n > 0 && h->odo[h->inicio] < odo_min) {
        h->inicio = (h->inicio + 1) % NAV_HIST_CAP;
        h->n--;
    }
}

static float hist_span(const nav_hist_t *h)
{
    if (h->n < 2) return 0.0f;
    return h->odo[hist_idx(h, h->n - 1)] - h->odo[h->inicio];
}

// Valor en odo, interpolado (con los extremos si cae afuera).
static float hist_interp(const nav_hist_t *h, float odo)
{
    if (h->n == 0) return 0.0f;
    if (odo <= h->odo[h->inicio]) return h->val[h->inicio];
    for (unsigned i = h->n - 1; i > 0; i--) {
        unsigned a = hist_idx(h, i - 1), b = hist_idx(h, i);
        if (h->odo[a] <= odo) {
            float d = h->odo[b] - h->odo[a];
            float t = d > 0 ? (odo - h->odo[a]) / d : 1.0f;
            return h->val[a] + t * (h->val[b] - h->val[a]);
        }
    }
    return h->val[hist_idx(h, h->n - 1)];
}

// Pendiente de val contra odo (cuadrados minimos).
static float hist_pendiente(const nav_hist_t *h)
{
    double so = 0, sv = 0, soo = 0, sov = 0;
    for (unsigned i = 0; i < h->n; i++) {
        unsigned k = hist_idx(h, i);
        so += h->odo[k]; sv += h->val[k];
        soo += (double)h->odo[k] * h->odo[k];
        sov += (double)h->odo[k] * h->val[k];
    }
    double den = h->n * soo - so * so;
    return den > 1e-9 ? (float)((h->n * sov - so * sv) / den) : 0.0f;
}

// --------------------------------------------------------- filtro de Bayes

void nav_loc_reset(nav_loc_t *l)
{
    for (int i = 0; i < MAPA_N; i++) l->p[i] = 1.0f / MAPA_N;
    hist_init(&l->hist, 0.02f);
    l->empezo = false;
    l->odo_ult = 0.0f;
    l->recorrido = 0.0f;
    l->ajuste = -1.0f;
}

static void normalizar(float *p)
{
    double s = 0;
    for (int i = 0; i < MAPA_N; i++) s += p[i];
    if (!(s > 0)) {
        for (int i = 0; i < MAPA_N; i++) p[i] = 1.0f / MAPA_N;
        return;
    }
    for (int i = 0; i < MAPA_N; i++) p[i] = (float)(p[i] / s);
}

void nav_loc_actualizar(nav_loc_t *l, float odo, float psi)
{
    hist_push(&l->hist, odo, psi);
    if (!l->empezo) {
        l->empezo = true;
        l->odo_ult = odo;
        return;
    }
    const float ds = odo - l->odo_ult;
    if (ds < LOC_PASO) return;
    l->odo_ult = odo;
    l->recorrido += ds;

    // Prediccion: correr ds, con incertidumbre por el error de escala de la
    // odometria. q[i] = sum_k ker[k] p[i - k].
    const float res = MAPA_RES_M;
    const float sig = 0.03f + 0.12f * ds;
    int k_hi = (int)((ds + 4 * sig) / res) + 1;
    int k_lo = -(int)(1 + (ds + 4 * sig) / res) - 1;
    if (k_hi - k_lo + 1 > LOC_KER_MAX) k_hi = k_lo + LOC_KER_MAX - 1;
    float ker[LOC_KER_MAX];
    double ks = 0;
    for (int k = k_lo; k <= k_hi; k++) {
        float z = (k * res - ds) / sig;
        ker[k - k_lo] = expf(-0.5f * z * z);
        ks += ker[k - k_lo];
    }
    for (int k = k_lo; k <= k_hi; k++) ker[k - k_lo] = (float)(ker[k - k_lo] / ks);
    for (int i = 0; i < MAPA_N; i++) {
        float acc = 0;
        for (int k = k_lo; k <= k_hi; k++) {
            int j = ((i - k) % MAPA_N + MAPA_N) % MAPA_N;
            acc += ker[k - k_lo] * l->p[j];
        }
        l->q[i] = acc;
    }
    memcpy(l->p, l->q, sizeof l->p);

    // Medicion: el giro del rumbo en los ultimos MAPA_W_M contra la firma.
    if (hist_span(&l->hist) >= MAPA_W_M) {
        const float dpsi = psi - hist_interp(&l->hist, odo - MAPA_W_M);
        const float c = -0.5f * LOC_GAMMA / (LOC_SIGMA * LOC_SIGMA);
        double z = 0;
        for (int i = 0; i < MAPA_N; i++) {
            float e = dpsi - MAPA_DPSI[i];
            float lik = expf(c * e * e);
            z += (double)l->p[i] * lik;
            l->p[i] *= lik + 1e-12f;
        }
        // Ajuste: cuanto explica la firma de la pared lo que se midio.
        // Siguiendo la isla, ninguna parte del borde encaja.
        l->ajuste = l->ajuste < 0 ? (float)z : 0.8f * l->ajuste + 0.2f * (float)z;
        normalizar(l->p);
        hist_recortar(&l->hist, odo - MAPA_W_M - 1.0f);
    }
}

void nav_loc_estimacion(const nav_loc_t *l, float *s_m, float *conf)
{
    int im = 0;
    for (int i = 1; i < MAPA_N; i++) if (l->p[i] > l->p[im]) im = i;
    const int n = (int)(1.0f / MAPA_RES_M + 0.5f);
    double c = 0;
    for (int k = -n; k <= n; k++) c += l->p[((im + k) % MAPA_N + MAPA_N) % MAPA_N];
    *s_m = im * MAPA_RES_M;
    *conf = (float)c;
}

// -------------------------------------------------------------- seguidor

static void seg_init(nav_seg_t *s)
{
    memset(s, 0, sizeof *s);
}

// Ley de seguimiento con el objeto a la izquierda a D_REF.
static nav_salida_t seg_paso(nav_seg_t *s, const nav_entrada_t *in, float dt)
{
    if (in->df_nueva) s->n_fr = in->df_m < FRENTE_MIN ? s->n_fr + 1 : 0;
    if (s->n_fr >= 2) {
        s->modo = NAV_SEG_ESQUIVA;
        return (nav_salida_t){ in->df_m < FRENTE_PARAR ? 0.0f : 0.1f, -0.9f };
    }
    const float dl = in->dl_m;
    if (!isfinite(dl) || dl > IZQ_PERDIDO) {
        s->perdido_s += dt;
        if (s->perdido_s < PERDIDO_ESPERA) {
            s->modo = NAV_SEG_SIGUE;
            return (nav_salida_t){ NAV_V_CRUCERO, s->w_prev };
        }
        s->modo = NAV_SEG_PERDIDO;
        return (nav_salida_t){ 0.15f, 0.5f };      // gira hacia el objeto
    }
    s->perdido_s = 0.0f;
    if (in->dl_nueva) {
        float dd = 0.0f;
        if (s->d_ok && in->t_s > s->t_prev) dd = (dl - s->d_prev) / (in->t_s - s->t_prev);
        s->d_ok = true;
        s->d_prev = dl;
        s->t_prev = in->t_s;
        s->dd_f = 0.8f * s->dd_f + 0.2f * clampf(dd, -1.0f, 1.0f);
    }
    const float w = clampf(1.5f * (dl - D_REF) + 1.5f * s->dd_f, -1.0f, 1.0f);
    s->w_prev = w;
    s->modo = NAV_SEG_SIGUE;
    return (nav_salida_t){ NAV_V_CRUCERO, w };
}

// ------------------------------------------------------------- navegador

static bool es_busqueda(nav_fase_t f)
{
    return f == NAV_GIRO_BUSQUEDA || f == NAV_APUNTAR || f == NAV_AVANZAR ||
           f == NAV_ALINEAR;
}

static void cambiar(nav_t *n, nav_fase_t f, float t)
{
    n->fase = f;
    n->t_fase = t;
    n->al_empezo = false;
    n->n_fr = 0;
}

static unsigned vueltas_en_curso(const nav_t *n, float psi)
{
    float g = psi - n->vuelta0;
    return g > 0 ? (unsigned)(g / DOS_PI) : 0;
}

static void salir_de_vueltas(nav_t *n, float psi)
{
    if (n->fase == NAV_VUELTAS) n->vueltas_previas += vueltas_en_curso(n, psi);
}

static void reiniciar(nav_t *n, const nav_entrada_t *in)
{
    salir_de_vueltas(n, in->psi);
    n->giro_empezo = false;
    n->hay_barrido = false;
    n->busquedas++;
    cambiar(n, NAV_GIRO_BUSQUEDA, in->t_s);
}

static void entrar_seguir(nav_t *n, const nav_entrada_t *in)
{
    cambiar(n, NAV_SEGUIR, in->t_s);
    seg_init(&n->seg);
    n->estable = false;
    n->med_ok = false;
    hist_init(&n->buf_dl, 0.0f);
    hist_init(&n->hist_psi, 0.05f);
    nav_loc_reset(&n->loc);
    n->t_busqueda = 0.0f;
    n->busquedas = 0;
}

static void entrar_vueltas(nav_t *n, const nav_entrada_t *in)
{
    n->vuelta0 = in->psi;
    hist_init(&n->hist_vuelta, 0.1f);
    cambiar(n, NAV_VUELTAS, in->t_s);
}

static bool revisar_cruce(nav_t *n, const nav_entrada_t *in)
{
    float s, conf;
    nav_loc_estimacion(&n->loc, &s, &conf);
    if (conf <= 0.95f || n->loc.recorrido <= 10.0f) return false;
    int i = (int)(s / MAPA_RES_M + 0.5f) % MAPA_N;
    if (!MAPA_CRUCE[i]) return false;
    n->d_esperada = MAPA_D_CRUCE[i];
    n->cruce_empezo = false;
    n->psi_obj = in->psi - PI_F / 2;
    n->cruces++;
    cambiar(n, NAV_CRUZAR_GIRO, in->t_s);
    return true;
}

// Lo que se hace siguiendo algo, segun la fase.
static void paso_seguir(nav_t *n, const nav_entrada_t *in)
{
    const float odo = in->odo_m, psi = in->psi, dl = in->dl_m;
    if (n->fase == NAV_SEGUIR) {
        // Prueba de curvatura: espera a que el seguimiento se asiente
        // (paralelo al objeto y a D_REF) y mide el giro del rumbo en 3 m.
        if (in->dl_nueva && isfinite(dl)) hist_push(&n->buf_dl, odo, dl);
        hist_recortar(&n->buf_dl, odo - 1.0f);
        bool paralelo = false;
        if (n->buf_dl.n >= 10 && hist_span(&n->buf_dl) > 0.8f) {
            paralelo = fabsf(hist_pendiente(&n->buf_dl)) < 0.1f;   // < ~6 grados
        }
        const bool malo = n->seg.modo != NAV_SEG_SIGUE ||
                          (isfinite(dl) && fabsf(dl - D_REF) > 0.3f) || !paralelo;
        if (!n->med_ok) {
            if (malo) {
                n->estable = false;
            } else {
                if (!n->estable) { n->estable = true; n->estable_desde = odo; }
                if (odo - n->estable_desde > 1.5f) {
                    n->med_ok = true; n->med_odo = odo; n->med_psi = psi;
                }
            }
        } else if (malo && n->seg.modo == NAV_SEG_ESQUIVA) {
            n->med_ok = false; n->estable = false;           // se rompio el tramo
        } else if (odo - n->med_odo >= 3.0f) {
            if (psi - n->med_psi > GRADOS(10.0f)) {
                entrar_vueltas(n, in);
            } else {
                cambiar(n, NAV_LOCALIZAR, in->t_s);
            }
        }
        nav_loc_actualizar(&n->loc, odo, psi);   // el filtro corre desde que engancha
        // Tambien en SEGUIR se consulta el filtro: si ya sabe donde esta y lo
        // medido encaja con la firma, cruza sin esperar la prueba. El ajuste y
        // el giro reciente evitan confiar en el filtro siguiendo la isla (ahi
        // la confianza sube igual, falsa).
        hist_push(&n->hist_psi, odo, psi);
        hist_recortar(&n->hist_psi, odo - 6.0f);
        if (n->fase == NAV_SEGUIR && n->loc.ajuste > 0.85f &&
            hist_span(&n->hist_psi) > 5.5f &&
            psi - n->hist_psi.val[n->hist_psi.inicio] < GRADOS(30.0f)) {
            revisar_cruce(n, in);
        }
        return;
    }
    if (n->fase == NAV_LOCALIZAR) {
        nav_loc_actualizar(&n->loc, odo, psi);
        revisar_cruce(n, in);
        return;
    }
    if (n->fase == NAV_VUELTAS) {
        // Verificacion continua: alrededor de la isla, 8 m son ~115 grados;
        // siguiendo una pared, <= 0. Si en los ultimos 8 m giro menos de 60,
        // no es la isla.
        hist_push(&n->hist_vuelta, odo, psi);
        hist_recortar(&n->hist_vuelta, odo - 8.5f);
        if (hist_span(&n->hist_vuelta) >= 8.0f &&
            psi - hist_interp(&n->hist_vuelta, odo - 8.0f) < GRADOS(60.0f)) {
            salir_de_vueltas(n, psi);
            n->descartes++;
            nav_loc_reset(&n->loc);
            cambiar(n, NAV_LOCALIZAR, in->t_s);
        }
    }
}

void nav_init(nav_t *n)
{
    memset(n, 0, sizeof *n);
    n->fase = NAV_GIRO_BUSQUEDA;
    n->primero = true;
    seg_init(&n->seg);
    nav_loc_reset(&n->loc);
}

static void revisar_fallas(nav_t *n, const nav_entrada_t *in, float dt)
{
    if (es_busqueda(n->fase)) n->t_busqueda += dt;
    if (n->t_busqueda > NAV_FALLA_BUSQUEDA_S) n->falla = NAV_FALLA_SIN_HALLAZGO;

    if (in->df_m < NAV_BLOQUEO_M) {
        if (!n->bloqueado) { n->bloqueado = true; n->bloqueo_desde = in->t_s; }
        if (in->t_s - n->bloqueo_desde > NAV_BLOQUEO_S) n->falla = NAV_FALLA_BLOQUEADO;
    } else {
        n->bloqueado = false;
    }

    if (n->busquedas >= NAV_FALLA_N_BUSQUEDAS) n->falla = NAV_FALLA_BUSQUEDAS;
}

static nav_salida_t control(nav_t *n, const nav_entrada_t *in, float dt)
{
    const float t = in->t_s, psi = in->psi, odo = in->odo_m;
    const float dl = in->dl_m, df = in->df_m;

    switch (n->fase) {
    case NAV_GIRO_BUSQUEDA:
        if (!n->giro_empezo) { n->giro_empezo = true; n->giro0 = psi; }
        if (in->df_nueva && isfinite(df) && df < BARRIDO_MAX &&
            (!n->hay_barrido || df < n->barrido_d)) {
            n->hay_barrido = true; n->barrido_d = df; n->barrido_psi = psi;
        }
        if (psi - n->giro0 >= DOS_PI) {
            if (n->hay_barrido) {
                float p = n->barrido_psi;
                n->psi_obj = p + DOS_PI * roundf((psi - p) / DOS_PI);
            } else {
                n->psi_obj = psi;
            }
            cambiar(n, NAV_APUNTAR, t);
        }
        return (nav_salida_t){ 0.0f, 0.8f };

    case NAV_APUNTAR: {
        float e = wrapf(n->psi_obj - psi);
        if (fabsf(e) < GRADOS(5.0f)) {
            n->psi_obj = psi; n->n_izq = 0;
            cambiar(n, NAV_AVANZAR, t);
        }
        return (nav_salida_t){ 0.0f, clampf(2 * e, -0.8f, 0.8f) };
    }

    case NAV_AVANZAR: {
        if (in->df_nueva) n->n_fr = df < FRENTE_MIN ? n->n_fr + 1 : 0;
        if (n->n_fr >= 2) {
            cambiar(n, NAV_ALINEAR, t);
            return (nav_salida_t){ 0.0f, 0.0f };
        }
        if (in->dl_nueva) n->n_izq = (isfinite(dl) && dl < 0.9f) ? n->n_izq + 1 : 0;
        if (n->n_izq >= 3) {
            entrar_seguir(n, in);
            return (nav_salida_t){ NAV_V_CRUCERO, 0.0f };
        }
        // Zigzag: el sonar no ve una pared muy oblicua.
        float ref = n->psi_obj + 0.45f * sinf(DOS_PI * (t - n->t_fase) / 4.0f);
        return (nav_salida_t){ 0.25f, clampf(2.5f * wrapf(ref - psi), -0.8f, 0.8f) };
    }

    case NAV_ALINEAR:
        if (!n->al_empezo) { n->al_empezo = true; n->al0 = psi; }
        if (isfinite(dl) && dl < 1.5f && df > 1.1f) {
            entrar_seguir(n, in);
            return (nav_salida_t){ 0.0f, 0.0f };
        }
        if (n->al0 - psi > DOS_PI) {                  // una vuelta sin exito
            reiniciar(n, in);
            return (nav_salida_t){ 0.0f, 0.0f };
        }
        return (nav_salida_t){ 0.0f, -0.6f };

    case NAV_SEGUIR:
    case NAV_LOCALIZAR:
    case NAV_VUELTAS: {
        nav_salida_t o = seg_paso(&n->seg, in, dt);
        if (n->seg.perdido_s > PERDIDO_MAX) {           // no hay nada a la izquierda
            reiniciar(n, in);
            return (nav_salida_t){ 0.0f, 0.0f };
        }
        paso_seguir(n, in);
        return o;
    }

    case NAV_CRUZAR_GIRO: {
        float e = wrapf(n->psi_obj - psi);
        if (fabsf(e) < GRADOS(4.0f)) cambiar(n, NAV_CRUZAR, t);
        return (nav_salida_t){ 0.0f, clampf(2 * e, -0.8f, 0.8f) };
    }

    case NAV_CRUZAR:
        if (!n->cruce_empezo) { n->cruce_empezo = true; n->odo_cruce = odo; }
        if (in->df_nueva) n->n_fr = df < 0.9f ? n->n_fr + 1 : 0;
        if (n->n_fr >= 2 || odo - n->odo_cruce >= n->d_esperada - 0.75f) {
            cambiar(n, NAV_ALINEAR, t);
            return (nav_salida_t){ 0.0f, 0.0f };
        }
        return (nav_salida_t){ 0.2f, clampf(2 * wrapf(n->psi_obj - psi), -0.5f, 0.5f) };

    default:
        return (nav_salida_t){ 0.0f, 0.0f };
    }
}

nav_salida_t nav_paso(nav_t *n, const nav_entrada_t *in)
{
    float dt = n->primero ? 0.0f : in->t_s - n->t_prev;
    if (dt < 0) dt = 0;
    if (n->primero) { n->primero = false; n->t_fase = in->t_s; }
    n->t_prev = in->t_s;
    n->psi_ult = in->psi;

    nav_salida_t o = control(n, in, dt);
    revisar_fallas(n, in, dt);
    if (n->falla != NAV_FALLA_NINGUNA) o = (nav_salida_t){ 0.0f, 0.0f };
    return o;
}

unsigned nav_vueltas(const nav_t *n)
{
    unsigned v = n->vueltas_previas;
    if (n->fase == NAV_VUELTAS) v += vueltas_en_curso(n, n->psi_ult);
    return v;
}

float nav_giro_vuelta(const nav_t *n, float psi)
{
    if (n->fase != NAV_VUELTAS) return 0.0f;
    float g = psi - n->vuelta0;
    if (g < 0) return 0.0f;
    return g - DOS_PI * (float)vueltas_en_curso(n, psi);
}

const char *nav_fase_name(nav_fase_t f)
{
    static const char *const N[NAV_N_FASES] = {
        [NAV_GIRO_BUSQUEDA] = "giro_busqueda",
        [NAV_APUNTAR] = "apuntar",
        [NAV_AVANZAR] = "avanzar",
        [NAV_ALINEAR] = "alinear",
        [NAV_SEGUIR] = "seguir",
        [NAV_LOCALIZAR] = "localizar",
        [NAV_VUELTAS] = "vueltas",
        [NAV_CRUZAR_GIRO] = "cruzar_giro",
        [NAV_CRUZAR] = "cruzar",
    };
    return (unsigned)f < NAV_N_FASES ? N[f] : "?";
}

const char *nav_falla_name(nav_falla_t f)
{
    switch (f) {
    case NAV_FALLA_NINGUNA:      return "ninguna";
    case NAV_FALLA_SIN_HALLAZGO: return "sin_hallazgo";
    case NAV_FALLA_BLOQUEADO:    return "bloqueado";
    case NAV_FALLA_BUSQUEDAS:    return "busquedas";
    }
    return "?";
}

// ------------------------------------------------------- velocidad -> RPM

void nav_ctrl_init(nav_ctrl_t *c)
{
    c->i = 0.0f;
}

void nav_ctrl_rpm(nav_ctrl_t *c, const nav_salida_t *cmd, float w_med,
                  float dt, float *rpm_a, float *rpm_b)
{
    if (cmd->v == 0.0f && cmd->w == 0.0f) {
        // Parado: sin integrador, para no arrancar con un giro acumulado.
        c->i = 0.0f;
        *rpm_a = *rpm_b = 0.0f;
        return;
    }
    const float e = cmd->w - w_med;
    c->i = clampf(c->i + NAV_KI_GIRO * e * dt, -NAV_I_GIRO_MAX, NAV_I_GIRO_MAX);
    const float base = cmd->v * NAV_RPM_POR_MPS;
    const float dif = cmd->w * NAV_RPM_POR_RADPS + NAV_KP_GIRO * e + c->i;  // B - A
    float a = base - dif / 2, b = base + dif / 2;
    // Si alguno se pasa, se escalan los dos: se conserva el giro.
    const float m = fmaxf(fabsf(a), fabsf(b));
    if (m > NAV_RPM_MAX) { a *= NAV_RPM_MAX / m; b *= NAV_RPM_MAX / m; }
    *rpm_a = a;
    *rpm_b = b;
}
