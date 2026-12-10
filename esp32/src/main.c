// Barco autonomo: control independiente de dos motores DC por WiFi y lectura
// de sonares.
//
//   laptop --MQTT barco/motor/cmd-->    ESP32 --PWM + IN1..IN4--> puente H
//   laptop --MQTT barco/motor/tune-->   ESP32 (ganancias del PI, registro)
//   laptop <--MQTT barco/motor/state--  ESP32
//   laptop <--MQTT barco/motor/log----  ESP32 (lazo a 100 Hz, a pedido)
//   laptop <--MQTT barco/sonar/state--  ESP32
//   laptop <--MQTT barco/bat/state----  ESP32 (divisor en GPIO35)
//   laptop <--MQTT barco/imu/state----  ESP32 (MPU-6050 por I2C)
//   laptop <--MQTT barco/telemetria---  ESP32 (todo junto, 10 Hz)
//   laptop --MQTT barco/fsm/cmd-->      ESP32 (ordenes a la maquina de estados)
//   laptop <--MQTT barco/fsm/estado---  ESP32 (maquina de estados, retenido)
//   laptop <--MQTT barco/fsm/evento---  ESP32 (cada transicion)
//   laptop <--MQTT barco/fsm/registro-  ESP32 (ultimas transiciones, a pedido)
//   joystick PS4 --Bluetooth-->         ESP32 (ordenes y comandos, en duty)
//   laptop <--MQTT barco/conexion-----  ESP32 (retenido; last will si se cae)
//
// El setpoint en RPM se convierte a duty con la curva calibrada de cada motor
// (motor_calibration.h). Con MOTOR_CLOSED_LOOP, un PI por motor corrige ese
// duty con la velocidad que miden los encoders AS5600 (speed_ctrl.h); si un
// encoder falla, los dos motores vuelven a la curva (lazo abierto).

#include "esp_log.h"

#include "motor_task.h"
#include "i2c_buses.h"
#include "wifi_only.h"
#include "mqtt_link.h"
#include "motor_cmd_subscriber.h"
#include "motor_state_publisher.h"
#include "motor_log_publisher.h"
#include "sonar_publisher.h"
#include "bat_monitor.h"
#include "imu_monitor.h"
#include "telemetria.h"
#include "joystick.h"
#include "fsm_task.h"
#include "nav_task.h"
#include "config.h"

static const char *TAG = "barco";

void app_main(void)
{
    // Los buses I2C primero: los usan los encoders (task de control) y la IMU.
    i2c_buses_init();

    // Despues los motores: quedan apagados antes de levantar la red.
    motor_task_start();

    // Sin secrets.ini no hay WiFi ni MQTT, pero el joystick funciona igual.
    if (wifi_only_start() && mqtt_link_init()) {
        motor_cmd_subscriber_init();
        mqtt_link_start();
        motor_state_publisher_start();
        motor_log_publisher_start();
        ESP_LOGI(TAG, "esperando comandos en %s", TOPIC_MOTOR_CMD);
    } else {
        ESP_LOGW(TAG, "sin WiFi/MQTT: solo joystick");
    }
    sonar_publisher_start();
    bat_monitor_start();
    imu_monitor_start();
    telemetria_start();

    // Al final: lee a todos los anteriores. El autotest les da tiempo a
    // arrancar.
    fsm_task_start();
    nav_task_start();
#if JOY_ENABLED
    joystick_start();
#else
    ESP_LOGW(TAG, "joystick deshabilitado (JOY_ENABLED 0): sin Bluetooth");
#endif

    // Todo corre en sus tasks: app_main termina y libera su stack.
    ESP_LOGI(TAG, "arranque completo");
}
