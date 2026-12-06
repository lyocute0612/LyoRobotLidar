#include "i2c_master.h"

#include <stdbool.h>

#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

// The onboard IMU has this bus to itself. Keep interrupts enabled and avoid
// the legacy I2C ISR, which can hang and reset the board on ESP-IDF 5.1.
enum { HALF_PERIOD_US = 5, STRETCH_US = 250, TRANSFER_US = 100000 };
static const gpio_num_t scl = I2C_MASTER_GPIO_SCL;
static const gpio_num_t sda = I2C_MASTER_GPIO_SDA;

static bool raise_clock(int64_t deadline)
{
    const int64_t stretch_deadline = esp_timer_get_time() + STRETCH_US;
    if (deadline > stretch_deadline) {
        deadline = stretch_deadline;
    }
    gpio_set_level(scl, 1);
    do {
        if (gpio_get_level(scl)) {
            esp_rom_delay_us(HALF_PERIOD_US);
            return esp_timer_get_time() < deadline;
        }
        esp_rom_delay_us(1);
    } while (esp_timer_get_time() < deadline);
    return false;
}

static esp_err_t stop(void)
{
    gpio_set_level(scl, 0);
    gpio_set_level(sda, 0);
    esp_rom_delay_us(HALF_PERIOD_US);
    const bool clock_released = raise_clock(esp_timer_get_time() + STRETCH_US);
    gpio_set_level(sda, 1);
    esp_rom_delay_us(HALF_PERIOD_US);
    return clock_released && gpio_get_level(sda) ? ESP_OK : ESP_ERR_TIMEOUT;
}

static esp_err_t start(int64_t deadline, bool repeated)
{
    gpio_set_level(sda, 1);
    esp_rom_delay_us(HALF_PERIOD_US);
    if (!raise_clock(deadline)) {
        return ESP_ERR_TIMEOUT;
    }
    if (!repeated && !gpio_get_level(sda)) {
        // Clear a slave interrupted mid-byte by a microcontroller reset.
        for (unsigned pulse = 0; pulse < 9 && !gpio_get_level(sda); ++pulse) {
            gpio_set_level(scl, 0);
            esp_rom_delay_us(HALF_PERIOD_US);
            if (!raise_clock(deadline)) {
                return ESP_ERR_TIMEOUT;
            }
        }
        if (stop() != ESP_OK) {
            return ESP_ERR_TIMEOUT;
        }
    }
    if (!gpio_get_level(sda)) {
        return ESP_ERR_TIMEOUT;
    }
    gpio_set_level(sda, 0);
    esp_rom_delay_us(HALF_PERIOD_US);
    gpio_set_level(scl, 0);
    return ESP_OK;
}

static bool clock_bit(int64_t deadline, bool release_data, bool *level)
{
    gpio_set_level(sda, release_data);
    esp_rom_delay_us(HALF_PERIOD_US);
    const bool raised = raise_clock(deadline);
    *level = gpio_get_level(sda);
    gpio_set_level(scl, 0);
    return raised;
}

static esp_err_t write_byte(int64_t deadline, uint8_t data)
{
    bool level;
    for (unsigned mask = 0x80; mask; mask >>= 1) {
        if (!clock_bit(deadline, data & mask, &level)) {
            return ESP_ERR_TIMEOUT;
        }
    }
    if (!clock_bit(deadline, true, &level)) {
        return ESP_ERR_TIMEOUT;
    }
    return level ? ESP_ERR_NOT_FOUND : ESP_OK;
}

static esp_err_t read_byte(int64_t deadline, uint8_t *data, bool last)
{
    bool level;
    uint8_t value = 0;
    for (unsigned bit = 0; bit < 8; ++bit) {
        if (!clock_bit(deadline, true, &level)) {
            return ESP_ERR_TIMEOUT;
        }
        value = (value << 1) | level;
    }
    if (!clock_bit(deadline, last, &level)) {
        return ESP_ERR_TIMEOUT;
    }
    *data = value;
    return ESP_OK;
}

static esp_err_t begin_register(int64_t deadline, uint8_t addr, uint8_t reg)
{
    esp_err_t status = start(deadline, false);
    if (status == ESP_OK) {
        status = write_byte(deadline, addr << 1);
    }
    if (status == ESP_OK) {
        status = write_byte(deadline, reg);
    }
    return status;
}

void I2C_Master_Init(void)
{
    const gpio_config_t config = {
        .pin_bit_mask = (UINT64_C(1) << scl) | (UINT64_C(1) << sda),
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_set_level(scl, 1);
    gpio_set_level(sda, 1);
    ESP_ERROR_CHECK(gpio_config(&config));
}

void I2C_Master_Delete(void)
{
    gpio_reset_pin(scl);
    gpio_reset_pin(sda);
}

esp_err_t I2C_Master_Read(uint8_t addr, uint8_t reg, uint16_t len, uint8_t *data)
{
    if (addr > 0x7f || !len || !data) {
        return ESP_ERR_INVALID_ARG;
    }
    const int64_t deadline = esp_timer_get_time() + TRANSFER_US;
    esp_err_t status = begin_register(deadline, addr, reg);
    if (status == ESP_OK) {
        status = start(deadline, true);
    }
    if (status == ESP_OK) {
        status = write_byte(deadline, (addr << 1) | 1);
    }
    for (uint16_t i = 0; i < len && status == ESP_OK; ++i) {
        status = read_byte(deadline, &data[i], i == len - 1);
    }
    const esp_err_t stopped = stop();
    return status == ESP_OK ? stopped : status;
}

uint8_t I2C_Master_Read_Byte(uint8_t addr, uint8_t reg)
{
    uint8_t data = 0;
    return I2C_Master_Read(addr, reg, 1, &data) == ESP_OK ? data : 0;
}

esp_err_t I2C_Master_Write(uint8_t addr, uint8_t reg, uint16_t len, uint8_t *data)
{
    if (addr > 0x7f || (len && !data)) {
        return ESP_ERR_INVALID_ARG;
    }
    const int64_t deadline = esp_timer_get_time() + TRANSFER_US;
    esp_err_t status = begin_register(deadline, addr, reg);
    for (uint16_t i = 0; i < len && status == ESP_OK; ++i) {
        status = write_byte(deadline, data[i]);
    }
    const esp_err_t stopped = stop();
    return status == ESP_OK ? stopped : status;
}

esp_err_t I2C_Master_Write_Byte(uint8_t addr, uint8_t reg, uint8_t data)
{
    return I2C_Master_Write(addr, reg, 1, &data);
}
