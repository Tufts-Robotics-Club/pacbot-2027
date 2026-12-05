// VL53L4CD driver, ported from ST's ULD (stm32duino/VL53L4CD 1.0.5). see vl53l4cd.h and LICENSE.
// COPYRIGHT(c) 2021 STMicroelectronics, BSD 3-clause.

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "vl53l4cd.h"

#define I2C_TIMEOUT_MS  10

// registers (16 bit addresses)
#define REG_I2C_SLAVE_DEVICE_ADDRESS          0x0001
#define REG_VHV_CONFIG_TIMEOUT_MACROP_LOOP_BOUND 0x0008
#define REG_OSC_FREQUENCY                     0x0006
#define REG_GPIO_HV_MUX_CTRL                  0x0030
#define REG_GPIO_TIO_HV_STATUS                0x0031
#define REG_RANGE_CONFIG_A                    0x005E
#define REG_RANGE_CONFIG_B                    0x0061
#define REG_INTERMEASUREMENT_MS               0x006C
#define REG_SYSTEM_INTERRUPT_CLEAR            0x0086
#define REG_SYSTEM_START                      0x0087
#define REG_RESULT_RANGE_STATUS               0x0089
#define REG_RESULT_OSC_CALIBRATE_VAL          0x00DE
#define REG_FIRMWARE_SYSTEM_STATUS            0x00E5
#define REG_IDENTIFICATION_MODEL_ID           0x010F

// ST's default configuration for registers 0x2D..0x87, copied as is from the ULD
static const uint8_t default_config[] = {
    0x12, // 0x2d : set bit 2 and 5 to 1 for fast plus mode (1MHz I2C), else don't touch
    0x00, // 0x2e : bit 0 if I2C pulled up at 1.8V, else set bit 0 to 1 (pull up at AVDD)
    0x00, // 0x2f : bit 0 if GPIO pulled up at 1.8V, else set bit 0 to 1 (pull up at AVDD)
    0x11, // 0x30 : set bit 4 to 0 for active high interrupt and 1 for active low (bits 3:0 must be 0x1)
    0x02, // 0x31 : bit 1 = interrupt depending on the polarity, use CheckForDataReady()
    0x00, 0x02, 0x08, 0x00, 0x08, 0x10, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0xff, 0x00, // 0x32..0x3f
    0x0F, 0x00, 0x00, 0x00, 0x00, 0x00,                                                 // 0x40..0x45
    0x20, // 0x46 : interrupt configuration, 0x20 = new sample ready
    0x0b, 0x00, 0x00, 0x02, 0x14, 0x21, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xc8, // 0x47..0x54
    0x00, 0x00, 0x38, 0xff, 0x01, 0x00, 0x08, 0x00, 0x00, 0x01, 0xcc, 0x07, 0x01, 0xf1, // 0x55..0x62
    0x05,       // 0x63
    0x00, 0xa0, // 0x64-0x65 : sigma threshold (mm in 14.2 format), default 90 mm
    0x00, 0x80, // 0x66-0x67 : min count rate (MCPS in 9.7 format)
    0x08, 0x38, 0x00, 0x00, // 0x68..0x6b
    0x00, 0x00, 0x0f, 0x89, // 0x6c..0x6f : intermeasurement period
    0x00, 0x00,             // 0x70..0x71
    0x00, 0x00,             // 0x72-0x73 : distance threshold high
    0x00, 0x00,             // 0x74-0x75 : distance threshold low
    0x00, 0x01, 0x07, 0x05, 0x06, 0x06, 0x00, 0x00, 0x02, 0xc7, 0xff, 0x9B, 0x00, 0x00, // 0x76..0x83
    0x00, 0x01, // 0x84..0x85
    0x00,       // 0x86 : clear interrupt
    0x00,       // 0x87 : start ranging
};
_Static_assert(sizeof(default_config) == 0x87 - 0x2D + 1, "default config has to cover 0x2d..0x87");

// ---------- i2c: register address goes first, big endian, then the data ----------

static esp_err_t read_regs(vl53l4cd_t *s, uint16_t reg, uint8_t *data, size_t len)
{
    uint8_t addr[2] = {reg >> 8, reg & 0xFF};
    return i2c_master_transmit_receive(s->i2c, addr, 2, data, len, I2C_TIMEOUT_MS);
}

static esp_err_t write_regs(vl53l4cd_t *s, uint16_t reg, const uint8_t *data, size_t len)
{
    uint8_t addr[2] = {reg >> 8, reg & 0xFF};
    i2c_master_transmit_multi_buffer_info_t parts[] = {
        {.write_buffer = addr, .buffer_size = 2},
        {.write_buffer = (uint8_t *)data, .buffer_size = len},
    };
    return i2c_master_multi_buffer_transmit(s->i2c, parts, 2, I2C_TIMEOUT_MS);
}

static esp_err_t rd_byte(vl53l4cd_t *s, uint16_t reg, uint8_t *v)
{
    return read_regs(s, reg, v, 1);
}

static esp_err_t rd_word(vl53l4cd_t *s, uint16_t reg, uint16_t *v)
{
    uint8_t b[2];
    esp_err_t err = read_regs(s, reg, b, 2);
    if (err == ESP_OK) {
        *v = ((uint16_t)b[0] << 8) | b[1];
    }
    return err;
}

static esp_err_t rd_dword(vl53l4cd_t *s, uint16_t reg, uint32_t *v)
{
    uint8_t b[4];
    esp_err_t err = read_regs(s, reg, b, 4);
    if (err == ESP_OK) {
        *v = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3];
    }
    return err;
}

static esp_err_t wr_byte(vl53l4cd_t *s, uint16_t reg, uint8_t v)
{
    return write_regs(s, reg, &v, 1);
}

static esp_err_t wr_word(vl53l4cd_t *s, uint16_t reg, uint16_t v)
{
    uint8_t b[2] = {v >> 8, v & 0xFF};
    return write_regs(s, reg, b, 2);
}

static esp_err_t wr_dword(vl53l4cd_t *s, uint16_t reg, uint32_t v)
{
    uint8_t b[4] = {v >> 24, (v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF};
    return write_regs(s, reg, b, 4);
}

// stop at the first i2c error instead of carrying on like the ULD does (it ORs the errors together)
#define TRY(x) do { esp_err_t err_ = (x); if (err_ != ESP_OK) return err_; } while (0)

// ---------- the driver ----------

esp_err_t vl53l4cd_wait_boot(vl53l4cd_t *s, uint32_t timeout_ms)
{
    for (uint32_t i = 0; i <= timeout_ms; i++) {
        uint8_t status = 0;
        // reads can fail while it's still booting, just keep trying until the timeout
        if (rd_byte(s, REG_FIRMWARE_SYSTEM_STATUS, &status) == ESP_OK && status == 0x03) {
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return ESP_ERR_TIMEOUT;
}

esp_err_t vl53l4cd_set_address(vl53l4cd_t *s, uint8_t new_addr)
{
    TRY(wr_byte(s, REG_I2C_SLAVE_DEVICE_ADDRESS, new_addr));
    return i2c_master_device_change_address(s->i2c, new_addr, I2C_TIMEOUT_MS);
}

esp_err_t vl53l4cd_get_sensor_id(vl53l4cd_t *s, uint16_t *id)
{
    return rd_word(s, REG_IDENTIFICATION_MODEL_ID, id);
}

esp_err_t vl53l4cd_clear_interrupt(vl53l4cd_t *s)
{
    return wr_byte(s, REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
}

esp_err_t vl53l4cd_stop_ranging(vl53l4cd_t *s)
{
    return wr_byte(s, REG_SYSTEM_START, 0x00);
}

esp_err_t vl53l4cd_check_for_data_ready(vl53l4cd_t *s, bool *ready)
{
    uint8_t status;
    TRY(rd_byte(s, REG_GPIO_TIO_HV_STATUS, &status));
    *ready = (status & 0x01) == s->ready_level;
    return ESP_OK;
}

// waits up to timeout_ms for a measurement (the ULD's 1000 x 1 ms loops)
static esp_err_t wait_data_ready(vl53l4cd_t *s, uint32_t timeout_ms)
{
    for (uint32_t i = 0; i <= timeout_ms; i++) {
        bool ready;
        TRY(vl53l4cd_check_for_data_ready(s, &ready));
        if (ready) {
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return ESP_ERR_TIMEOUT;
}

esp_err_t vl53l4cd_set_range_timing(vl53l4cd_t *s, uint32_t timing_budget_ms, uint32_t inter_measurement_ms)
{
    if (timing_budget_ms < 10 || timing_budget_ms > 200) {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t osc_frequency;
    TRY(rd_word(s, REG_OSC_FREQUENCY, &osc_frequency));
    if (osc_frequency == 0) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    uint32_t timing_budget_us = timing_budget_ms * 1000;
    uint32_t macro_period_us = (uint32_t)(2304 * (0x40000000 / (uint32_t)osc_frequency)) >> 6;

    if (inter_measurement_ms == 0) {
        // continuous mode
        TRY(wr_dword(s, REG_INTERMEASUREMENT_MS, 0));
        timing_budget_us -= 2500;
    } else if (inter_measurement_ms > timing_budget_ms) {
        // autonomous low power mode
        uint16_t clock_pll;
        TRY(rd_word(s, REG_RESULT_OSC_CALIBRATE_VAL, &clock_pll));
        clock_pll &= 0x3FF;
        float factor = 1.055f * (float)inter_measurement_ms * (float)clock_pll;
        TRY(wr_dword(s, REG_INTERMEASUREMENT_MS, (uint32_t)factor));
        timing_budget_us -= 4300;
        timing_budget_us /= 2;
    } else {
        return ESP_ERR_INVALID_ARG;
    }

    // the budget is written as (ls_byte + 1) x 2^ms_byte macro periods, for both range configs
    const uint32_t multipliers[2] = {16, 12};
    const uint16_t regs[2] = {REG_RANGE_CONFIG_A, REG_RANGE_CONFIG_B};
    timing_budget_us <<= 12;
    for (int k = 0; k < 2; k++) {
        uint32_t tmp = macro_period_us * multipliers[k];
        uint32_t ls_byte = ((timing_budget_us + ((tmp >> 6) >> 1)) / (tmp >> 6)) - 1;
        uint16_t ms_byte = 0;
        while ((ls_byte & 0xFFFFFF00U) > 0U) {
            ls_byte >>= 1;
            ms_byte++;
        }
        TRY(wr_word(s, regs[k], (uint16_t)((ms_byte << 8) + (ls_byte & 0xFF))));
    }
    return ESP_OK;
}

esp_err_t vl53l4cd_sensor_init(vl53l4cd_t *s)
{
    TRY(vl53l4cd_wait_boot(s, 1000));

    // load the default configuration one register at a time, like the ULD
    for (int i = 0; i < (int)sizeof(default_config); i++) {
        TRY(wr_byte(s, 0x2D + i, default_config[i]));
    }

    // interrupt polarity: bit 4 of GPIO_HV_MUX_CTRL set = active low, so "ready" reads as 0
    uint8_t mux;
    TRY(rd_byte(s, REG_GPIO_HV_MUX_CTRL, &mux));
    s->ready_level = (mux & 0x10) ? 0 : 1;

    // start VHV (the sensor's own calibration) and wait for it to finish
    TRY(wr_byte(s, REG_SYSTEM_START, 0x40));
    TRY(wait_data_ready(s, 1000));

    TRY(vl53l4cd_clear_interrupt(s));
    TRY(vl53l4cd_stop_ranging(s));
    TRY(wr_byte(s, REG_VHV_CONFIG_TIMEOUT_MACROP_LOOP_BOUND, 0x09));
    TRY(wr_byte(s, 0x0B, 0x00));
    TRY(wr_word(s, 0x0024, 0x500));

    return vl53l4cd_set_range_timing(s, 50, 0);
}

esp_err_t vl53l4cd_start_ranging(vl53l4cd_t *s)
{
    uint32_t inter;
    TRY(rd_dword(s, REG_INTERMEASUREMENT_MS, &inter));
    // 0x21 = continuous mode, 0x40 = autonomous mode
    TRY(wr_byte(s, REG_SYSTEM_START, inter == 0 ? 0x21 : 0x40));
    TRY(wait_data_ready(s, 1000));
    return vl53l4cd_clear_interrupt(s);
}

esp_err_t vl53l4cd_get_result(vl53l4cd_t *s, vl53l4cd_result_t *r)
{
    // the ULD's range status codes, indexed by the raw status register
    static const uint8_t status_rtn[24] = {255, 255, 255, 5, 2, 4, 1, 7, 3, 0, 255, 255,
                                           9, 13, 255, 255, 255, 255, 10, 6, 255, 255, 11, 12};

    // 0x89 status, 0x8C spad count, 0x8E signal rate, 0x90 ambient rate, 0x92 sigma, 0x96 distance:
    // one 15 byte read covers all of them
    uint8_t b[15];
    TRY(read_regs(s, REG_RESULT_RANGE_STATUS, b, sizeof(b)));

    memset(r, 0, sizeof(*r));
    uint8_t raw = b[0] & 0x1F;
    r->range_status = raw < 24 ? status_rtn[raw] : raw;
    r->number_of_spad = (((uint16_t)b[3] << 8) | b[4]) / 256;
    if (r->number_of_spad == 0) {
        r->range_status = 255;
        return ESP_OK;
    }
    r->signal_rate_kcps = (((uint16_t)b[5] << 8) | b[6]) * 8u;
    r->ambient_rate_kcps = (((uint16_t)b[7] << 8) | b[8]) * 8u;
    r->sigma_mm = (((uint16_t)b[9] << 8) | b[10]) / 4;
    r->distance_mm = ((uint16_t)b[13] << 8) | b[14];
    return ESP_OK;
}
