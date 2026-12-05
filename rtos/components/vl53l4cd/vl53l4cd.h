// VL53L4CD time of flight sensor driver for the esp-idf i2c master driver.
// ported to C from ST's ULD driver as shipped in stm32duino/VL53L4CD 1.0.5 (the arduino library the
// pacbot-sensors TOF-Sensor code used). same register writes and math, see LICENSE for ST's BSD license.
//
// changes from the arduino version:
//   - talks through an i2c_master_dev_handle_t instead of Wire
//   - a sensor that doesnt answer returns an error instead of retrying forever
//   - waits are vTaskDelay so other tasks keep running
//   - addresses are 7 bit (0x29), not the 8 bit form ST uses (0x52)
//   - get_result reads all the result registers in one i2c read instead of six
//   - only the functions the robot uses (no xtalk, thresholds, temperature update)
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "driver/i2c_master.h"

#define VL53L4CD_DEFAULT_ADDR  0x29     // every sensor starts here after power on / XSHUT
#define VL53L4CD_MODEL_ID      0xEBAA

typedef struct {
    i2c_master_dev_handle_t i2c;
    uint8_t ready_level;    // what the interrupt status bit reads when a new range is ready (set by sensor_init)
} vl53l4cd_t;

typedef struct {
    // 0 = good. 1 sigma (noise) high, 2 signal too weak (nothing there), 3 closer than it can measure,
    // 4 phase out of bounds (nothing there / too far), 5-13 other errors, 255 no target at all
    uint8_t range_status;
    uint16_t distance_mm;
    uint16_t sigma_mm;          // estimated noise of this reading
    uint32_t signal_rate_kcps;
    uint32_t ambient_rate_kcps;
    uint16_t number_of_spad;
} vl53l4cd_result_t;

// waits until the sensor has finished booting (after XSHUT goes high)
esp_err_t vl53l4cd_wait_boot(vl53l4cd_t *s, uint32_t timeout_ms);

// moves the sensor to a new 7 bit address and points s->i2c at it
esp_err_t vl53l4cd_set_address(vl53l4cd_t *s, uint8_t new_addr);

esp_err_t vl53l4cd_get_sensor_id(vl53l4cd_t *s, uint16_t *id);

// loads ST's default settings and calibrates (VHV). blocks ~10-100 ms. timing budget ends up at 50 ms
esp_err_t vl53l4cd_sensor_init(vl53l4cd_t *s);

// timing_budget_ms 10..200 = how long each measurement takes (longer = less noise).
// inter_measurement_ms 0 = measure back to back (continuous), otherwise a period > the budget
esp_err_t vl53l4cd_set_range_timing(vl53l4cd_t *s, uint32_t timing_budget_ms, uint32_t inter_measurement_ms);

// starts ranging and waits for the first measurement
esp_err_t vl53l4cd_start_ranging(vl53l4cd_t *s);
esp_err_t vl53l4cd_stop_ranging(vl53l4cd_t *s);

esp_err_t vl53l4cd_check_for_data_ready(vl53l4cd_t *s, bool *ready);
esp_err_t vl53l4cd_get_result(vl53l4cd_t *s, vl53l4cd_result_t *r);

// has to be called after reading a result or no new one comes
esp_err_t vl53l4cd_clear_interrupt(vl53l4cd_t *s);
