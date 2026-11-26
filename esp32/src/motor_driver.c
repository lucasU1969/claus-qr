#include "motor_driver.h"
#include "cmd_parser.h"
#include "config.h"
#include "pins.h"

#include <math.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"

#define PWM_MODE    LEDC_LOW_SPEED_MODE
#define PWM_TIMER   LEDC_TIMER_0
#define PWM_FULL    (1 << PWM_RESOLUTION_BITS)

typedef struct {
    gpio_num_t     in1, in2;
    int            en_pin;
    ledc_channel_t channel;
    int            sign;
} motor_hw_t;

static const motor_hw_t HW[MOTOR_COUNT] = {
    { PIN_MOTOR_A_IN1, PIN_MOTOR_A_IN2, PIN_MOTOR_A_EN, LEDC_CHANNEL_0, MOTOR_A_SIGN },
    { PIN_MOTOR_B_IN1, PIN_MOTOR_B_IN2, PIN_MOTOR_B_EN, LEDC_CHANNEL_1, MOTOR_B_SIGN },
};

void motor_driver_init(void)
{
    const ledc_timer_config_t timer = {
        .speed_mode      = PWM_MODE,
        .timer_num       = PWM_TIMER,
        .duty_resolution = PWM_RESOLUTION_BITS,
        .freq_hz         = PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    for (int i = 0; i < MOTOR_COUNT; i++) {
        gpio_reset_pin(HW[i].in1);
        gpio_reset_pin(HW[i].in2);
        gpio_set_direction(HW[i].in1, GPIO_MODE_OUTPUT);
        gpio_set_direction(HW[i].in2, GPIO_MODE_OUTPUT);
        gpio_set_level(HW[i].in1, 0);
        gpio_set_level(HW[i].in2, 0);

        const ledc_channel_config_t ch = {
            .speed_mode = PWM_MODE,
            .channel    = HW[i].channel,
            .timer_sel  = PWM_TIMER,
            .gpio_num   = HW[i].en_pin,
            .duty       = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch));
    }
}

void motor_driver_set(int motor, float duty_pct)
{
    if (motor < 0 || motor >= MOTOR_COUNT) return;
    const motor_hw_t *m = &HW[motor];

    float signed_duty = duty_pct * (float)m->sign;
    float mag = fminf(fabsf(signed_duty), MOTOR_MAX_DUTY_PCT);

    gpio_set_level(m->in1, signed_duty > 0.0f);
    gpio_set_level(m->in2, signed_duty < 0.0f);

    uint32_t counts = (uint32_t)lroundf(mag * PWM_FULL / 100.0f);
    ledc_set_duty(PWM_MODE, m->channel, counts);
    ledc_update_duty(PWM_MODE, m->channel);
}
