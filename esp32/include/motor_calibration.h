// Curva duty -> RPM de cada motor (un solo sentido; se usa el modulo y se
// aplica el signo aparte). Los puntos van en orden creciente de rpm y duty.
// El primer punto es el arranque: el duty mas bajo con el que el eje gira.
//
// Medida el 2026-12-09 con la helice en el agua, el barco amarrado y la
// bateria del barco: scripts/ensayo.py curva --desde 60 --paso 2.5
// (datos/curva_20261209_172504.csv). Por debajo de 67.5 % ninguno gira.
// Amarrado da algo mas de rpm que navegando; el PI corrige la diferencia.
#pragma once

#include "motor_logic.h"

static const curve_point_t CURVE_A_POINTS[] = {
    // { rpm, duty_pct }
    {   60.0f,   67.5f },
    {   72.6f,   70.0f },
    {   85.0f,   72.5f },
    {   98.0f,   75.0f },
    {  112.6f,   77.5f },
    {  126.7f,   80.0f },
    {  140.3f,   82.5f },
    {  154.5f,   85.0f },
    {  169.0f,   87.5f },
    {  183.4f,   90.0f },
    {  196.2f,   92.5f },
    {  205.9f,   95.0f },
    {  213.0f,   97.5f },
    {  215.7f,  100.0f },
};

static const curve_point_t CURVE_B_POINTS[] = {
    // { rpm, duty_pct }
    {   59.7f,   67.5f },
    {   72.9f,   70.0f },
    {   87.3f,   72.5f },
    {  101.0f,   75.0f },
    {  113.8f,   77.5f },
    {  127.6f,   80.0f },
    {  142.4f,   82.5f },
    {  154.9f,   85.0f },
    {  170.4f,   87.5f },
    {  184.2f,   90.0f },
    {  196.1f,   92.5f },
    {  204.4f,   95.0f },
    {  210.5f,   97.5f },
    {  212.5f,  100.0f },
};

#define CURVE_LEN(a) (sizeof(a) / sizeof((a)[0]))
