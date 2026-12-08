#include "i2c_buses.h"
#include "pins.h"

#include "esp_log.h"

static const char *TAG = "i2c";

static const struct {
    int sda, scl;
} PINS[I2C_BUS_COUNT] = {
    [I2C_BUS_0] = { PIN_I2C0_SDA, PIN_I2C0_SCL },
    [I2C_BUS_1] = { PIN_I2C1_SDA, PIN_I2C1_SCL },
};

static i2c_master_bus_handle_t s_bus[I2C_BUS_COUNT];

esp_err_t i2c_buses_init(void)
{
    esp_err_t first_err = ESP_OK;
    for (int i = 0; i < I2C_BUS_COUNT; i++) {
        if (s_bus[i]) continue;
        const i2c_master_bus_config_t cfg = {
            .i2c_port          = i,
            .sda_io_num        = PINS[i].sda,
            .scl_io_num        = PINS[i].scl,
            .clk_source        = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            // Los internos (~45k) solo ayudan: cada bus necesita pull-ups
            // externos (los del GY-521 en el bus 0, 4.7k en el bus 1).
            .flags.enable_internal_pullup = true,
        };
        esp_err_t err = i2c_new_master_bus(&cfg, &s_bus[i]);
        if (err != ESP_OK) {
            s_bus[i] = NULL;
            ESP_LOGE(TAG, "no se pudo crear el bus %d (SDA %d, SCL %d): %s",
                     i, PINS[i].sda, PINS[i].scl, esp_err_to_name(err));
            if (first_err == ESP_OK) first_err = err;
            continue;
        }
        ESP_LOGI(TAG, "bus %d listo (SDA %d, SCL %d)",
                 i, PINS[i].sda, PINS[i].scl);
    }
    return first_err;
}

i2c_master_bus_handle_t i2c_bus_get(i2c_bus_id_t bus)
{
    return (bus >= 0 && bus < I2C_BUS_COUNT) ? s_bus[bus] : NULL;
}
