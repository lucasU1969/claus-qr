// Publica cada medicion en TOPIC_SONAR_STATE y la muestra por el monitor.
#pragma once

// Llamar despues de mqtt_link_start(). Lanza tambien la task de sonares.
void sonar_publisher_start(void);
