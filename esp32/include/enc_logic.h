// Logica pura del encoder magnetico AS5600 (angulo absoluto de 12 bits):
// decodificacion de registros, odometria, velocidad y deteccion de motor
// trabado. Sin dependencias de ESP-IDF: se testea en la PC (ver tests/).
//
// Portado de la practica 11 (stm32/src/encoder.c), con estado por encoder
// (hay uno por motor), float en vez de punto fijo, y un filtro definido por
// constante de tiempo para que no dependa de la frecuencia de muestreo.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define ENC_COUNTS_PER_REV  4096
#define ENC_WINDOW_MAX      8

// Entre dos muestras el eje tiene que girar menos de media vuelta, o el
// desenvolvimiento se equivoca de sentido. Con un hueco mas largo que esto se
// descarta la historia y se vuelve a sincronizar (a 214 RPM, media vuelta
// tarda 140 ms).
#define ENC_MAX_GAP_US      100000u

// ---- Registros del AS5600 ----

typedef enum {
    ENC_MAGNET_OK = 0,
    ENC_MAGNET_WEAK,     // ML: mide, pero el iman esta lejos o es debil
    ENC_MAGNET_STRONG,   // MH: mide, pero el iman esta demasiado cerca
    ENC_MAGNET_NONE,     // sin MD: no hay iman, el angulo no sirve
} enc_magnet_t;

// Registro STATUS (0x0B): MD bit 5, ML bit 4, MH bit 3.
enc_magnet_t enc_magnet_from_status(uint8_t status);
const char *enc_magnet_name(enc_magnet_t m);

// RAW ANGLE (0x0C alto, 0x0D bajo): 12 bits.
uint16_t enc_raw_from_bytes(uint8_t hi, uint8_t lo);

// ---- Estimacion de velocidad ----

typedef struct {
    // Parametros (enc_est_init)
    int      sign;         // +1 / -1
    uint8_t  window;       // muestras de la ventana, 1..ENC_WINDOW_MAX
    float    tau_ms;       // constante de tiempo del filtro; 0 = sin filtro
    uint8_t  fail_limit;   // lecturas fallidas seguidas para darlo por caido

    // Estado
    bool     have_prev;
    uint16_t prev_angle;
    uint32_t prev_us;
    int32_t  position;     // cuentas acumuladas con signo, sin saltos
    int32_t  win_pos[ENC_WINDOW_MAX];
    uint32_t win_us[ENC_WINDOW_MAX];
    uint8_t  win_idx, win_fill;
    uint8_t  fails;
    bool     sensor_ok;    // respondio en las ultimas fail_limit lecturas
    bool     valid;        // hay velocidad: sensor ok y ventana llena
    float    rpm_raw;      // de la ventana, sin filtrar
    float    rpm;          // filtrada
} enc_est_t;

void enc_est_init(enc_est_t *e, int sign, unsigned window, float tau_ms,
                  unsigned fail_limit);

// Una lectura buena del angulo (0..4095) tomada en t_us (reloj de us; la
// resta sin signo tolera que de la vuelta).
void enc_est_sample(enc_est_t *e, uint16_t angle, uint32_t t_us);

// Una lectura fallida. Tras fail_limit seguidas: sensor caido, velocidad en
// 0 y se resincroniza cuando vuelva. La odometria se conserva.
void enc_est_fail(enc_est_t *e);

// Descarta la historia de velocidad (p. ej. se perdio el iman) sin tocar la
// odometria. Vuelve a ser valida cuando se llena la ventana otra vez.
void enc_est_resync(enc_est_t *e);

// ---- Motor trabado ----

// Duty alto y el eje quieto durante un tiempo: encoder suelto, iman corrido
// o el eje frenado. No se marca con duty bajo, porque el eje sigue girando
// por inercia al frenar y la helice puede girar arrastrada por el agua.
typedef struct {
    bool     counting;
    uint32_t since_ms;
    bool     stalled;
} enc_stall_t;

// Umbrales en config.h (ENC_STALL_*). Devuelve si esta trabado.
bool enc_stall_update(enc_stall_t *s, float duty_abs, float rpm_abs,
                      bool rpm_valid, uint32_t now_ms);
