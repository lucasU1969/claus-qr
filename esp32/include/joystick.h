// Joystick de PS4 por Bluetooth (Bluepad32 + BTstack) manejando los motores.
#pragma once

#include <stdbool.h>

// Inicializa Bluetooth y corre el loop de BTstack.
void joystick_run(void);

typedef struct {
    bool  conectado;    // hay un joystick aceptado
    float stick_max;    // el eje mas desplazado de los dos sticks, 0..1
} joystick_estado_t;

// Lo que la maquina de estados necesita del joystick. Thread-safe.
void joystick_get(joystick_estado_t *out);
