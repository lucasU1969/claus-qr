// Curva duty -> RPM de cada motor (un solo sentido; se usa el modulo y se
// aplica el signo aparte). Los puntos van en orden creciente de rpm y duty.
// El primer punto es el arranque: el duty mas bajo con el que el eje gira.
//
// ATENCION: VALORES PROVISORIOS, medidos con el motor de la practica 11 y NO
// con los motores del barco. Reemplazar por la medicion de cada motor, con la
// helice en el agua y la bateria del barco (ver README.md, "Calibracion").
#pragma once

#include "motor_logic.h"

static const curve_point_t CURVE_A_POINTS[] = {
    // { rpm, duty_pct }
    {  50.0f,  75.0f },
    {  66.0f,  80.0f },
    {  86.0f,  85.0f },
    { 106.0f,  90.0f },
    { 121.0f,  95.0f },
    { 128.0f, 100.0f },
};

static const curve_point_t CURVE_B_POINTS[] = {
    // { rpm, duty_pct }
    {  50.0f,  75.0f },
    {  66.0f,  80.0f },
    {  86.0f,  85.0f },
    { 106.0f,  90.0f },
    { 121.0f,  95.0f },
    { 128.0f, 100.0f },
};

#define CURVE_LEN(a) (sizeof(a) / sizeof((a)[0]))
