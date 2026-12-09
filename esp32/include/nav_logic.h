// Navegador del modo autonomo (ver "Modo autonomo" en FSM.md): logica pura,
// sin hardware ni FreeRTOS, que se prueba en la PC (tests/test_nav_logic.c).
//
// Arranca desde cualquier lugar del lago y termina dando vueltas antihorarias
// alrededor de la isla, a NAV_D_REF de ella:
//
//   GIRO_BUSQUEDA  gira en el lugar una vuelta y anota lo mas cercano adelante
//   APUNTAR        se orienta hacia eso
//   AVANZAR        va hacia alla en zigzag (el sonar ve mejor las paredes
//                  oblicuas) hasta tener algo a la izquierda o adelante
//   ALINEAR        gira a la derecha hasta dejar el objeto a la izquierda
//   SEGUIR         lo sigue a NAV_D_REF; prueba de curvatura: si en 3 m el
//                  rumbo sube mas de 10 grados, es la isla
//   LOCALIZAR      es la pared: el filtro de Bayes compara el giro del rumbo
//                  con la firma de la pared (mapa_ref.h) hasta saber donde esta
//   CRUZAR_GIRO    en el centro de una zona de cruce, gira 90 grados a la
//   CRUZAR         derecha y va derecho hacia la isla
//   VUELTAS        sigue la isla y cuenta las vueltas con el rumbo acumulado
//
// Las entradas son el rumbo acumulado (giroscopo), la distancia recorrida
// (odometria) y los dos sonares; la salida, velocidad y velocidad de giro.
// nav_ctrl_* las pasa a RPM de cada motor.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "mapa_ref.h"

typedef enum {
    NAV_GIRO_BUSQUEDA = 0,
    NAV_APUNTAR,
    NAV_AVANZAR,
    NAV_ALINEAR,
    NAV_SEGUIR,
    NAV_LOCALIZAR,
    NAV_VUELTAS,
    NAV_CRUZAR_GIRO,
    NAV_CRUZAR,
    NAV_N_FASES,
} nav_fase_t;

// Por que el navegador no puede seguir (FSM_EV_AUTO_FALLA).
typedef enum {
    NAV_FALLA_NINGUNA = 0,
    NAV_FALLA_SIN_HALLAZGO,   // NAV_FALLA_BUSQUEDA_S buscando sin enganchar nada
    NAV_FALLA_BLOQUEADO,      // algo adelante a < NAV_BLOQUEO_M por NAV_BLOQUEO_S
    NAV_FALLA_BUSQUEDAS,      // NAV_FALLA_N_BUSQUEDAS busquedas seguidas sin exito
} nav_falla_t;

typedef struct {
    float t_s;          // tiempo (s), creciente
    float psi;          // rumbo acumulado (rad, antihorario, sin envolver)
    float odo_m;        // distancia recorrida acumulada (m)
    float dl_m;         // sonar izquierdo, ultima medicion; INFINITY sin eco
    float df_m;         // sonar delantero, idem
    bool  dl_nueva;     // llego una medicion del izquierdo desde el paso anterior
    bool  df_nueva;
} nav_entrada_t;

typedef struct {
    float v;            // m/s, > 0 adelante
    float w;            // rad/s, > 0 antihorario (a babor)
} nav_salida_t;

// Historial (odometria, valor) a lo largo del recorrido: un punto cada
// `paso` metros como minimo, para que no se llene con el barco quieto.
#define NAV_HIST_CAP  160

typedef struct {
    float    odo[NAV_HIST_CAP];
    float    val[NAV_HIST_CAP];
    unsigned inicio, n;
    float    paso;
} nav_hist_t;

// ---- Filtro de Bayes sobre la posicion a lo largo de la pared ----

typedef struct {
    float      p[MAPA_N];       // probabilidad de cada punto de mapa_ref.h
    float      q[MAPA_N];       // auxiliar de la prediccion
    nav_hist_t hist;            // rumbo vs odometria, para el giro en MAPA_W_M
    bool       empezo;
    float      odo_ult;         // odometria de la ultima actualizacion
    float      recorrido;       // metros desde el reset
    float      ajuste;          // cuanto explica la firma lo medido; < 0 = sin dato
} nav_loc_t;

void nav_loc_reset(nav_loc_t *l);
// Cada NAV_LOC_PASO_M recorridos: prediccion (correr lo recorrido) y, con
// MAPA_W_M de historial, medicion (el giro del rumbo contra la firma).
void nav_loc_actualizar(nav_loc_t *l, float odo, float psi);
// Punto mas probable (m a lo largo de la referencia) y la probabilidad
// a +-1 m de el.
void nav_loc_estimacion(const nav_loc_t *l, float *s_m, float *conf);

// ---- Seguimiento con el objeto a la izquierda ----

typedef enum { NAV_SEG_SIGUE = 0, NAV_SEG_ESQUIVA, NAV_SEG_PERDIDO } nav_seg_modo_t;

typedef struct {
    bool     d_ok;              // hay una medicion anterior del izquierdo
    float    d_prev, t_prev;
    float    dd_f;              // derivada de la distancia, filtrada
    float    w_prev;
    float    perdido_s;         // cuanto hace que no ve nada a la izquierda
    unsigned n_fr;              // mediciones seguidas con algo cerca adelante
    nav_seg_modo_t modo;
} nav_seg_t;

// ---- El navegador ----

typedef struct {
    nav_fase_t fase;
    float      t_fase;          // cuando empezo la fase
    float      t_prev;
    float      psi_ult;         // rumbo del ultimo paso
    bool       primero;

    nav_seg_t  seg;
    nav_loc_t  loc;

    // busqueda
    bool     giro_empezo;
    float    giro0;
    bool     hay_barrido;
    float    barrido_d, barrido_psi;    // lo mas cercano visto en el giro
    float    psi_obj;
    unsigned n_fr, n_izq;
    bool     al_empezo;
    float    al0;

    // SEGUIR: prueba de curvatura
    nav_hist_t buf_dl;          // distancia izquierda vs odometria (1 m)
    nav_hist_t hist_psi;        // rumbo vs odometria (6 m)
    bool     estable;
    float    estable_desde;
    bool     med_ok;
    float    med_odo, med_psi;

    // CRUZAR
    float    d_esperada;
    bool     cruce_empezo;
    float    odo_cruce;

    // VUELTAS
    float      vuelta0;         // rumbo al empezar a seguir la isla
    nav_hist_t hist_vuelta;     // rumbo vs odometria (8 m), para verificar
    unsigned   vueltas_previas; // completas en tramos de VUELTAS anteriores

    // fallas
    float    t_busqueda;        // segundos buscando desde el ultimo SEGUIR
    float    bloqueo_desde;
    bool     bloqueado;
    unsigned busquedas;         // reinicios sin llegar a SEGUIR
    nav_falla_t falla;

    // estadisticas
    unsigned descartes;         // VUELTAS que resultaron ser la pared
    unsigned cruces;
} nav_t;

void nav_init(nav_t *n);
nav_salida_t nav_paso(nav_t *n, const nav_entrada_t *in);

// Vueltas completas alrededor de la isla desde nav_init (con el rumbo del
// ultimo paso).
unsigned nav_vueltas(const nav_t *n);
// En VUELTAS: lo girado en la vuelta en curso (rad, 0..2 pi). Si no, 0.
float nav_giro_vuelta(const nav_t *n, float psi);

const char *nav_fase_name(nav_fase_t f);
const char *nav_falla_name(nav_falla_t f);

// ---- De velocidad y giro a RPM de cada motor ----
//
// La velocidad va en lazo abierto (NAV_RPM_POR_MPS). El giro, en lazo
// cerrado con el giroscopo: feedforward (NAV_RPM_POR_RADPS) mas un PI sobre
// el error de velocidad de giro. El motor A es el izquierdo: para girar a
// babor (w > 0) el B empuja mas.
typedef struct {
    float i;                    // integrador del PI de giro (RPM)
} nav_ctrl_t;

void nav_ctrl_init(nav_ctrl_t *c);
// w_med: velocidad de giro medida (rad/s, antihorario). dt en s.
void nav_ctrl_rpm(nav_ctrl_t *c, const nav_salida_t *cmd, float w_med,
                  float dt, float *rpm_a, float *rpm_b);
