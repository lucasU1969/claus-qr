// Telemetria estable: una task que cada TELEM_PERIOD_MS arma el estado del
// barco (estado_barco.c) y lo publica entero en TOPIC_TELEMETRIA, con numero
// de secuencia y la edad de cada dato. Los topics de cada sensor siguen.
#pragma once

// Sin MQTT la task sigue corriendo (los mensajes se descartan) y el numero de
// secuencia avanza: del lado de la laptop se ven como perdidos.
void telemetria_start(void);
