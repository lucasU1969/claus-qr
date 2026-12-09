// WiFi station (de las practicas 10 y 11) que se reconecta sola, con backoff
// exponencial. No bloquea al caller: el cliente MQTT tolera arranque sin IP.
#pragma once

#include <stdbool.h>

bool wifi_only_start(void);
