#include "sonar_task.h"
#include "config.h"
#include "pins.h"

#include <stdlib.h>
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

#define SONAR_COUNT        3
#define SONAR_TASK_PRIO    6     // debajo del control de motores (10)
#define SONAR_STACK_BYTES  3072
#define SONAR_CORE         1     // el WiFi corre en el core 0

_Static_assert(SONAR_ECHO_TIMEOUT_MS < SONAR_SLOT_MS,
               "el timeout del eco tiene que entrar en el turno");
_Static_assert(SONAR_1_ENABLED || SONAR_2_ENABLED || SONAR_3_ENABLED,
               "no hay ningun sonar habilitado");

typedef struct {
    gpio_num_t trig, echo;
    bool       enabled;
    float      scale;
    int        offset_mm;
} sonar_hw_t;

static const sonar_hw_t HW[SONAR_COUNT] = {
    { PIN_US1_TRIG, PIN_US1_ECHO, SONAR_1_ENABLED,
      SONAR_1_SCALE, SONAR_1_OFFSET_MM },
    { PIN_US2_TRIG, PIN_US2_ECHO, SONAR_2_ENABLED,
      SONAR_2_SCALE, SONAR_2_OFFSET_MM },
    { PIN_US3_TRIG, PIN_US3_ECHO, SONAR_3_ENABLED,
      SONAR_3_SCALE, SONAR_3_OFFSET_MM },
};

// Captura del pulso en curso. Solo hay una interrupcion de ECHO habilitada a
// la vez; la task lee estos campos despues de deshabilitarla.
static volatile int64_t s_rise_us;
static volatile int64_t s_fall_us;
static TaskHandle_t     s_task;
static QueueHandle_t    s_out;

// Ultima medicion de cada sensor (seq 0: todavia no midio).
static sonar_reading_t  s_last[SONAR_COUNT];
static portMUX_TYPE     s_last_lock = portMUX_INITIALIZER_UNLOCKED;

static void IRAM_ATTR echo_isr(void *arg)
{
    gpio_num_t pin = (gpio_num_t)(intptr_t)arg;
    int64_t now = esp_timer_get_time();

    if (gpio_get_level(pin)) {
        if (!s_rise_us) s_rise_us = now;
    } else if (s_rise_us && !s_fall_us) {
        s_fall_us = now;
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(s_task, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

static void sonar_gpio_init(void)
{
    // Se instala desde la task para que la ISR corra en su mismo core.
    ESP_ERROR_CHECK(gpio_install_isr_service(0));

    for (int i = 0; i < SONAR_COUNT; i++) {
        if (!HW[i].enabled) continue;

        gpio_reset_pin(HW[i].trig);
        gpio_set_direction(HW[i].trig, GPIO_MODE_OUTPUT);
        gpio_set_level(HW[i].trig, 0);

        // GPIO34..39 no tienen pull interno.
        const gpio_config_t echo = {
            .pin_bit_mask = 1ULL << HW[i].echo,
            .mode         = GPIO_MODE_INPUT,
            .pull_down_en = HW[i].echo < GPIO_NUM_34 ? GPIO_PULLDOWN_ENABLE
                                                     : GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_ANYEDGE,
        };
        ESP_ERROR_CHECK(gpio_config(&echo));
        ESP_ERROR_CHECK(gpio_intr_disable(HW[i].echo));
        ESP_ERROR_CHECK(gpio_isr_handler_add(
            HW[i].echo, echo_isr, (void *)(intptr_t)HW[i].echo));
        // isr_handler_add habilita la interrupcion: apagarla hasta medir.
        ESP_ERROR_CHECK(gpio_intr_disable(HW[i].echo));
    }
}

static sonar_result_t measure(const sonar_hw_t *hw)
{
    if (gpio_get_level(hw->echo)) {
        return (sonar_result_t){ .status = SONAR_ECHO_STUCK };
    }

    s_rise_us = 0;
    s_fall_us = 0;
    ulTaskNotifyTake(pdTRUE, 0);          // descartar avisos viejos
    gpio_intr_enable(hw->echo);

    gpio_set_level(hw->trig, 1);
    esp_rom_delay_us(10);
    gpio_set_level(hw->trig, 0);

    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(SONAR_ECHO_TIMEOUT_MS));
    gpio_intr_disable(hw->echo);

    int64_t rise = s_rise_us, fall = s_fall_us;
    return sonar_evaluate(rise != 0, fall != 0,
                          fall ? (uint32_t)(fall - rise) : 0,
                          hw->scale, hw->offset_mm);
}

static void sonar_task(void *arg)
{
    (void)arg;
    sonar_gpio_init();

    uint32_t seq[SONAR_COUNT] = {0};
    TickType_t last = xTaskGetTickCount();

    while (1) {
        for (int i = 0; i < SONAR_COUNT; i++) {
            if (!HW[i].enabled) continue;

            const sonar_reading_t r = {
                .id     = i + 1,
                .seq    = ++seq[i],
                .ts_ms  = (uint32_t)(esp_timer_get_time() / 1000),
                .result = measure(&HW[i]),
            };
            taskENTER_CRITICAL(&s_last_lock);
            s_last[i] = r;
            taskEXIT_CRITICAL(&s_last_lock);
            xQueueSend(s_out, &r, 0);
            vTaskDelayUntil(&last, pdMS_TO_TICKS(SONAR_SLOT_MS));
        }
    }
}

void sonar_task_start(QueueHandle_t out)
{
    s_out = out;
    if (xTaskCreatePinnedToCore(sonar_task, "sonar", SONAR_STACK_BYTES, NULL,
                                SONAR_TASK_PRIO, &s_task, SONAR_CORE) != pdPASS) {
        abort();
    }
}

bool sonar_task_last(int id, sonar_reading_t *out)
{
    if (id < 1 || id > SONAR_COUNT) return false;
    taskENTER_CRITICAL(&s_last_lock);
    *out = s_last[id - 1];
    taskEXIT_CRITICAL(&s_last_lock);
    return out->seq != 0;
}
