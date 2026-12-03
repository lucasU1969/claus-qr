// WiFi station con reconnect-on-disconnect (de las practicas 10 y 11).
// No bloquea al caller: el cliente MQTT tolera arranque sin IP.
#pragma once

#include <stdbool.h>

bool wifi_only_start(void);
