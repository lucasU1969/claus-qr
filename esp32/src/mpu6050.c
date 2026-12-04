#include "mpu6050.h"
#include "config.h"
#include "pins.h"

#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#define MPU_ADDR          0x68   // AD0 a GND (7 bits: ESP-IDF no lo corre)
#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_ACCEL_XOUT_H  0x3B
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

#define I2C_TIMEOUT_MS    20

static const char *TAG = "mpu6050";

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;

static esp_err_t write_reg(uint8_t reg, uint8_t val)
{
    const uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof buf, I2C_TIMEOUT_MS);
}

static esp_err_t read_regs(uint8_t reg, uint8_t *out, size_t n)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, out, n,
                                       I2C_TIMEOUT_MS);
}

static esp_err_t bus_create(void)
{
    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port          = -1,   // el primero libre
        .sda_io_num        = PIN_I2C_SDA,
        .scl_io_num        = PIN_I2C_SCL,
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) return err;

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = MPU_ADDR,
        .scl_speed_hz    = IMU_I2C_HZ,
    };
    return i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
}

esp_err_t mpu_init(bool log_errors)
{
    if (!s_bus) {
        esp_err_t err = bus_create();
        if (err != ESP_OK) {
            if (log_errors) ESP_LOGE(TAG, "no se pudo crear el bus I2C: %s",
                     esp_err_to_name(err));
            return err;
        }
    }

    i2c_master_bus_reset(s_bus);

    uint8_t who = 0;
    esp_err_t err = read_regs(REG_WHO_AM_I, &who, 1);
    if (err != ESP_OK) {
        if (log_errors) ESP_LOGE(TAG, "sin respuesta en 0x%02x (cableado, AD0, VCC): %s",
                 MPU_ADDR, esp_err_to_name(err));
        return err;
    }
    // 0x68 original, 0x98 y 0x72 clones
    if (who != 0x68 && who != 0x98 && who != 0x72) {
        if (log_errors) ESP_LOGE(TAG, "WHO_AM_I = 0x%02x: no parece un MPU-6050", who);
        return ESP_ERR_NOT_FOUND;
    }

    // Reset del sensor: deja los registros en un estado conocido aunque
    // venga de una falla.
    if ((err = write_reg(REG_PWR_MGMT_1, 0x80)) != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(100));

    // Despertar con el reloj del giroscopio X (mas estable que el interno).
    if ((err = write_reg(REG_PWR_MGMT_1, 0x01)) != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(10));

    // Filtro pasa bajos de ~44 Hz: saca la vibracion de los motores.
    if ((err = write_reg(REG_CONFIG, 0x03)) != ESP_OK) return err;
    if ((err = write_reg(REG_SMPLRT_DIV, 9)) != ESP_OK) return err;
    if ((err = write_reg(REG_GYRO_CONFIG, 0x00)) != ESP_OK) return err;
    if ((err = write_reg(REG_ACCEL_CONFIG, 0x00)) != ESP_OK) return err;

    ESP_LOGI(TAG, "MPU-6050 listo (WHO_AM_I 0x%02x)", who);
    return ESP_OK;
}

esp_err_t mpu_read(mpu_raw_t *out)
{
    uint8_t b[14];
    esp_err_t err = read_regs(REG_ACCEL_XOUT_H, b, sizeof b);
    if (err != ESP_OK) return err;

    // Big-endian (MSB primero). b[6..7] es la temperatura.
    for (int i = 0; i < 3; i++) {
        out->acc[i]  = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
        out->gyro[i] = (int16_t)((b[8 + 2 * i] << 8) | b[8 + 2 * i + 1]);
    }
    return ESP_OK;
}
