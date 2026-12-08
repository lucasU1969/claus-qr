#include "as5600.h"
#include "enc_logic.h"
#include "config.h"

#define AS5600_ADDR       0x36   // 7 bits, fija
#define REG_STATUS        0x0B
#define REG_RAW_ANGLE     0x0C   // 0x0C alto, 0x0D bajo
#define REG_AGC           0x1A

static esp_err_t read_regs(as5600_t *s, uint8_t reg, uint8_t *out, size_t n)
{
    if (!s->dev) return ESP_ERR_INVALID_STATE;
    return i2c_master_transmit_receive(s->dev, &reg, 1, out, n,
                                       ENC_I2C_TIMEOUT_MS);
}

esp_err_t as5600_init(as5600_t *s, i2c_master_bus_handle_t bus)
{
    s->dev = NULL;
    if (!bus) return ESP_ERR_INVALID_STATE;
    const i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = AS5600_ADDR,
        .scl_speed_hz    = ENC_I2C_HZ,
    };
    esp_err_t err = i2c_master_bus_add_device(bus, &cfg, &s->dev);
    if (err != ESP_OK) s->dev = NULL;
    return err;
}

esp_err_t as5600_read_raw(as5600_t *s, uint16_t *angle)
{
    uint8_t b[2];
    esp_err_t err = read_regs(s, REG_RAW_ANGLE, b, sizeof b);
    if (err == ESP_OK) *angle = enc_raw_from_bytes(b[0], b[1]);
    return err;
}

esp_err_t as5600_read_status(as5600_t *s, uint8_t *status, uint8_t *agc)
{
    esp_err_t err = read_regs(s, REG_STATUS, status, 1);
    if (err != ESP_OK) return err;
    return read_regs(s, REG_AGC, agc, 1);
}
