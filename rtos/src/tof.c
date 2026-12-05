// four VL53L4CD wall sensors, ported from the pacbot-sensors TOF-Sensor arduino code (tof-sensor/src/main.cpp).
// same idea as theirs:
//   - every sensor powers up at i2c address 0x29, so at boot all of them are held off with XSHUT and turned on
//     one at a time, each moving to its own address before the next one turns on
//   - a sensor that stops answering or stops giving readings is marked lost, held off, and retried every
//     TOF_RETRY_MS. a sensor that resets falls back to 0x29, which no working sensor uses, so it cant collide
//   - the offsets get subtracted, and "nothing in range" is reported as that instead of a junk distance
// differences: it's a freertos task polling at TOF_HZ, the timing budget is TOF_BUDGET_MS instead of 200 ms, and
// the readings go to motor_task (tof_latest) and the server instead of usb serial

#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "vl53l4cd.h"

#include "comms.h"
#include "config.h"
#include "i2c_bus.h"
#include "tof.h"

static const char *TAG = "tof";

static const int xshut_pins[NUM_TOF] = TOF_XSHUT_PINS;
static const int offsets_mm[NUM_TOF] = TOF_OFFSETS_MM;
static const char *const names[NUM_TOF] = {"front", "right", "back", "left"};

// size 1 so we always just grab the newest value
static QueueHandle_t tof_mailbox;

static vl53l4cd_t sensors[NUM_TOF];

static struct {
    bool alive;               // set up and ranging
    int64_t last_data_ms;     // when it last gave a reading (or came up)
    int64_t last_retry_ms;    // when we last tried to bring it back
    bool quiet;               // already said why it's down, dont repeat it on every retry
} track[NUM_TOF];

static tof_data_t data;   // only tof_task touches this, everyone else gets a copy through the mailbox

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

// to usb serial and to the server (dropped if wifi isnt up yet)
static void report(const char *fmt, int i, const char *detail)
{
    // a retry that fails the same way again stays quiet, so a missing sensor doesnt fill the log every second
    if (track[i].quiet) {
        return;
    }
    char msg[MSG_LEN];
    snprintf(msg, sizeof(msg), fmt, i + 1, names[i], detail);
    ESP_LOGW(TAG, "%s", msg);
    comms_send(msg);
}

static void sensor_power(int i, bool on)
{
    gpio_set_level(xshut_pins[i], on);
    vTaskDelay(pdMS_TO_TICKS(10));   // same 10 ms the arduino library waits
}

// power cycles sensor i with XSHUT and brings it up at its own address. every other sensor is either held off
// or already at its own address, so 0x29 is free for this one
static bool sensor_init(int i)
{
    vl53l4cd_t *s = &sensors[i];
    uint8_t addr = TOF_FIRST_ADDR + i;

    sensor_power(i, false);
    sensor_power(i, true);

    // fresh out of XSHUT it's back at the default address
    esp_err_t err = i2c_master_device_change_address(s->i2c, VL53L4CD_DEFAULT_ADDR, 10);

    // quick check first so a missing sensor fails in ~1 ms instead of waiting out every timeout
    if (err == ESP_OK && i2c_master_probe(i2c_bus(), VL53L4CD_DEFAULT_ADDR, 10) != ESP_OK) {
        report("tof %d (%s): no response at 0x29 (check wiring/power)%s", i, "");
        track[i].quiet = true;
        sensor_power(i, false);
        return false;
    }

    uint16_t id = 0;
    if (err == ESP_OK) err = vl53l4cd_wait_boot(s, 100);
    if (err == ESP_OK) err = vl53l4cd_set_address(s, addr);
    if (err == ESP_OK) err = vl53l4cd_get_sensor_id(s, &id);
    if (err == ESP_OK && id != VL53L4CD_MODEL_ID) err = ESP_ERR_INVALID_RESPONSE;
    if (err == ESP_OK) err = vl53l4cd_sensor_init(s);
    if (err == ESP_OK) err = vl53l4cd_set_range_timing(s, TOF_BUDGET_MS, 0);
    if (err == ESP_OK) err = vl53l4cd_start_ranging(s);

    if (err != ESP_OK) {
        report("tof %d (%s): setup failed (%s)", i, esp_err_to_name(err));
        track[i].quiet = true;
        sensor_power(i, false);
        return false;
    }

    track[i].alive = true;
    track[i].quiet = false;
    track[i].last_data_ms = now_ms();
    data.state[i] = TOF_WAITING;
    char where[8];
    snprintf(where, sizeof(where), "0x%02X", addr);
    report("tof %d (%s): ready at %s", i, where);
    return true;
}

static void sensor_lost(int i, const char *why)
{
    report("tof %d (%s): lost (%s), will retry", i, why);
    track[i].alive = false;
    track[i].last_retry_ms = now_ms();
    data.state[i] = TOF_LOST;
    sensor_power(i, false);
}

static void sensor_poll(int i)
{
    vl53l4cd_t *s = &sensors[i];
    int64_t now = now_ms();

    if (!track[i].alive) {
        if (now - track[i].last_retry_ms >= TOF_RETRY_MS) {
            track[i].last_retry_ms = now;
            sensor_init(i);
        }
        return;
    }

    bool ready = false;
    if (vl53l4cd_check_for_data_ready(s, &ready) != ESP_OK) {
        sensor_lost(i, "i2c error");
        return;
    }
    if (!ready) {
        if (now - track[i].last_data_ms > TOF_STALE_MS) {
            sensor_lost(i, "no data");
        }
        return;
    }

    vl53l4cd_result_t r;
    if (vl53l4cd_get_result(s, &r) != ESP_OK || vl53l4cd_clear_interrupt(s) != ESP_OK) {
        sensor_lost(i, "i2c error");
        return;
    }
    track[i].last_data_ms = now;

    data.status[i] = r.range_status;
    if (r.range_status == 0) {
        data.mm[i] = r.distance_mm > offsets_mm[i] ? r.distance_mm - offsets_mm[i] : 0;
        data.state[i] = TOF_OK;
    } else if (r.range_status == 2 || r.range_status == 4 || r.range_status == 255) {
        // 2 = signal too weak, 4 = phase out of bounds, 255 = no target: nothing within range
        data.state[i] = TOF_FAR;
    } else {
        data.state[i] = TOF_BAD;
    }
}

static void tof_task(void *arg)
{
    // hold every sensor off, then bring them up one at a time
    for (int i = 0; i < NUM_TOF; i++) {
        gpio_set_level(xshut_pins[i], 0);
        data.state[i] = TOF_LOST;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    for (int i = 0; i < NUM_TOF; i++) {
        sensor_init(i);
        track[i].last_retry_ms = now_ms();
    }

    TickType_t last_wake = xTaskGetTickCount();
    while (1) {
        for (int i = 0; i < NUM_TOF; i++) {
            sensor_poll(i);
        }
        data.t_us = esp_timer_get_time();
        xQueueOverwrite(tof_mailbox, &data);

        // keeps a steady TOF_HZ even if reading the sensors takes a while
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1000 / TOF_HZ));
    }
}

// sends "tof F:123 R:far B:-- L:wait" to the server TOF_REPORT_HZ times a second, for console.py's panel.
// its own low priority task on core 0 so it never slows down the sensors
static void tof_report_task(void *arg)
{
    static const char letters[NUM_TOF] = {'F', 'R', 'B', 'L'};
    TickType_t last_wake = xTaskGetTickCount();
    tof_data_t d;
    char msg[MSG_LEN];

    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1000 / TOF_REPORT_HZ));
        if (!tof_latest(&d)) {
            continue;
        }
        int len = snprintf(msg, sizeof(msg), "tof");
        for (int i = 0; i < NUM_TOF && len < (int)sizeof(msg); i++) {
            switch (d.state[i]) {
            case TOF_OK:      len += snprintf(msg + len, sizeof(msg) - len, " %c:%u", letters[i], d.mm[i]); break;
            case TOF_FAR:     len += snprintf(msg + len, sizeof(msg) - len, " %c:far", letters[i]); break;
            case TOF_BAD:     len += snprintf(msg + len, sizeof(msg) - len, " %c:bad%u", letters[i], d.status[i]); break;
            case TOF_WAITING: len += snprintf(msg + len, sizeof(msg) - len, " %c:wait", letters[i]); break;
            default:          len += snprintf(msg + len, sizeof(msg) - len, " %c:--", letters[i]); break;
            }
        }
        comms_send(msg);
    }
}

void tof_start(void)
{
    tof_mailbox = xQueueCreate(1, sizeof(tof_data_t));

    // XSHUT pins start low (sensors off) before they're even outputs
    uint64_t mask = 0;
    for (int i = 0; i < NUM_TOF; i++) {
        mask |= 1ULL << xshut_pins[i];
    }
    gpio_config_t io = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_OUTPUT,
    };
    for (int i = 0; i < NUM_TOF; i++) {
        gpio_set_level(xshut_pins[i], 0);
    }
    ESP_ERROR_CHECK(gpio_config(&io));

    // one i2c device per sensor. they all start at 0x29 and sensor_init moves each one to its own address
    for (int i = 0; i < NUM_TOF; i++) {
        i2c_device_config_t dev = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = VL53L4CD_DEFAULT_ADDR,
            .scl_speed_hz = I2C_HZ,
        };
        ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus(), &dev, &sensors[i].i2c));
    }

    xTaskCreatePinnedToCore(tof_task, "tof", STACK_TOF, NULL, PRIO_TOF, NULL, RT_CORE);
    if (SEND_TOF) {
        xTaskCreatePinnedToCore(tof_report_task, "tof_report", STACK_STATS, NULL, PRIO_STATS, NULL, COMMS_CORE);
    }
}

bool tof_latest(tof_data_t *out)
{
    return xQueuePeek(tof_mailbox, out, 0) == pdTRUE;
}
