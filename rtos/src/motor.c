#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_attr.h"
#include "esp_err.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "driver/gptimer.h"
#include "driver/gpio.h"
#include "driver/ledc.h"

#include "config.h"
#include "motor.h"
#include "encoder.h"
#include "comms.h"
#include "tof.h"

// size 1 so a new command replaces the old one
static QueueHandle_t cmd_mailbox;

static TaskHandle_t motor_task_handle;

// indexed by ENC_LEFT (0) / ENC_RIGHT (1). each motor has two L293D inputs and gets one PWM channel on each:
//   first input:  left = 1A (pin 2),  right = 3A (pin 10)
//   second input: left = 2A (pin 7),  right = 4A (pin 15)
// these pins are for pwm
static const int first_input_pins[2] = {LEFT_1A, RIGHT_3A}; 
static const int second_input_pins[2] = {LEFT_2A, RIGHT_4A};
static const ledc_channel_t first_input_channels[2] = {LEDC_CHANNEL_0, LEDC_CHANNEL_1};
static const ledc_channel_t second_input_channels[2] = {LEDC_CHANNEL_2, LEDC_CHANNEL_3};

#define PWM_MAX 1023  // 10 bit duty so the speed control can make steps smaller than 1%

// board directions, in clockwise order so +1 is a 90 deg cw turn and -1 is a 90 deg ccw turn
typedef enum {
    NORTH,  // 0
    EAST,   // 1
    SOUTH,  // 2
    WEST,   // 3
    NO_DIR  // not a direction command
} dir_t;

static dir_t facing = NORTH;  // assume we start facing north

// master on/off for both motors. off = L293D outputs float so the motors coast
static void motors_enable(bool on)
{
    gpio_set_level(LEFT_EN, on);
    gpio_set_level(RIGHT_EN, on);
}

static void pwm_channel_start(int pin, ledc_channel_t channel)
{
    ledc_channel_config_t ch_cfg = { //settings for a pwm channel in a struct
        .gpio_num = pin, //pin used for pwm
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = channel,
        .timer_sel = LEDC_TIMER_0, //attach channel to a timer
        .duty = 0,   // both inputs low = brake
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
}

static void motor_pins_start(void)
{
    // EN starts low (the pull downs hold it there during boot too) until the PWM is set up
    gpio_config_t en_cfg = {
        .pin_bit_mask = (1ULL << LEFT_EN) | (1ULL << RIGHT_EN),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&en_cfg));
    motors_enable(false);

    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = MOTOR_PWM_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    for (int i = 0; i < 2; i++) {
        pwm_channel_start(first_input_pins[i], first_input_channels[i]);
        pwm_channel_start(second_input_pins[i], second_input_channels[i]);
    }

    motors_enable(true);
}

// last duty written to each channel. the speed control calls set_motor every tick, so only talk to the
// PWM hardware when the duty actually changes
static uint32_t channel_duty[LEDC_CHANNEL_MAX];

static void set_channel(ledc_channel_t channel, float percent)
{
    uint32_t duty = (uint32_t)(percent * PWM_MAX / 100.0f + 0.5f);
    if (duty == channel_duty[channel]) {
        return;
    }
    channel_duty[channel] = duty;
    if (duty == 0) {
        // 0 (brake, or the side we're switching off when reversing): turn the channel's output off so the pin sits
        // low. ledc_update_duty would first busy wait until the last duty change finished, up to 2 PWM cycles
        // (6.7 ms) if the speed control changed it just before. a stop right after a control tick took a 4.1 ms
        // motor_task tick in a vstep test. ledc_stop never waits. the next nonzero duty turns the output back on
        ledc_stop(LEDC_LOW_SPEED_MODE, channel, 0);
        return;
    }
    ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, channel);
}

// signed duty in percent, -100..100. negative = backward, 0 = brake
// the PWM goes on one input and the other stays low, so the off part of each cycle brakes instead of coasting
static void set_motor(enc_side_t side, float duty)
{
    if (duty > 100) duty = 100;
    if (duty < -100) duty = -100;

    // drop the old side to 0 first so both inputs are never high at the same time
    if (duty >= 0) {
        set_channel(first_input_channels[side], 0);
        set_channel(second_input_channels[side], duty);
    } else {
        set_channel(second_input_channels[side], 0);
        set_channel(first_input_channels[side], -duty);
    }
}

static void motors_stop(void)
{
    set_motor(ENC_LEFT, 0);
    set_motor(ENC_RIGHT, 0);
}

// ---------- feedforward: what duty gives what speed ----------
// measured with tune.py's sweep on the floor, new chassis, 12/4: the average of two runs 8 min apart (they agreed
// within 4% from 30% up, up to 15% apart below 20%). motors on the 9V battery (~8.3 V, not re-measured for these runs),
// esp32 on its own battery through a 5V LDO into VIN, with a capacitor across each battery (without the one on the
// esp32's battery it reset as soon as the motors started).
// each row is a duty and the steady speed each wheel reached at that duty, in encoder counts/s.
// to get a speed we look up the duty in between. 10% is where the wheels stop moving on the floor (the deadband).
// the left motor is weaker: it barely turns until ~15% and is 5-8% slower at the top, so each side has its own column
// a drained battery is slower at the same duty, the PI makes up the difference
#define FF_TABLE_VOLTS 8.28f   // battery voltage the table was measured at (approximate, see above)

typedef struct {
    float duty;
    float cps[2];   // [ENC_LEFT], [ENC_RIGHT], counts per second
} ff_point_t;

static const ff_point_t ff_table[] = {
    { 10,  {    0,    0 } },   // deadband
    { 12,  {  158,  530 } },
    { 15,  {  551, 1096 } },
    { 20,  { 1378, 1676 } },
    { 30,  { 2066, 2193 } },
    { 40,  { 2518, 2596 } },
    { 60,  { 3565, 3699 } },
    { 80,  { 4543, 4832 } },
    { 100, { 5751, 6317 } },
};
#define FF_POINTS (int)(sizeof(ff_table) / sizeof(ff_table[0]))

// duty (%) that should give this wheel this speed (counts/s). backward is the same table flipped
static float ff_duty(enc_side_t side, float cps)
{
    float speed = fabsf(cps);
    if (speed < 1.0f) {
        return 0;
    }

    // find the two rows the speed falls between (past the last row it keeps the last slope)
    int i = 1;
    while (i < FF_POINTS - 1 && speed > ff_table[i].cps[side]) {
        i++;
    } //then i is first index for point on lut that gives counts/sec higher than desired

    const ff_point_t *lo = &ff_table[i - 1]; //lut point right above desired
    const ff_point_t *hi = &ff_table[i]; //lut point right below desired
    float span = hi->cps[side] - lo->cps[side]; //how far apart the two rows are
    if (span <= 0) {
        // two rows with the same speed (bad table), dont divide by zero
        return cps > 0 ? hi->duty : -hi->duty; // just pick the hi one
    }
    // duty = low duty + (desired cps - low cps)(hi duty - lo duty) / (hi cps - low cps)
    float duty = lo->duty + (speed - lo->cps[side]) * (hi->duty - lo->duty) / span;

    return cps > 0 ? duty : -duty;
}

static float mm_s_to_cps(float mm_s)
{
    return mm_s / MM_PER_COUNT;
}

// ---------- measured speed ----------
// each wheel's speed = how many counts it moved over the last SPEED_WINDOW ticks (~20 ms), updated every tick.
// count_hist keeps the count from each of the last 20 ticks (a ring buffer) and time_hist the clock time of
// each one. dividing by the REAL time between them (not "20 ticks = 20 ms") means a late tick cant fake a speed
#define SPEED_WINDOW 20

static int32_t count_hist[2][SPEED_WINDOW];
static int64_t time_hist[SPEED_WINDOW];   // esp_timer time of each slot, microseconds since boot
static int hist_idx;                      // which slot holds the oldest reading (the one ~20 ticks ago)
static float measured_cps[2];             // latest measured speed of each wheel, counts/s

// called once per motor_task tick
static void speed_measure(void)
{
    int64_t now_us = esp_timer_get_time();
    int64_t then_us = time_hist[hist_idx];               // when the oldest reading was taken
    float seconds = (now_us - then_us) / 1000000.0f;    // real time between them, ~0.020 s

    for (int side = 0; side < 2; side++) {
        int32_t now = encoder_count(side);
        int32_t then = count_hist[side][hist_idx];      // count ~20 ticks ago
        count_hist[side][hist_idx] = now;               // this slot now holds the newest count
        if (then_us > 0 && seconds > 0) {               // then_us is 0 for the first 20 ticks after boot
            measured_cps[side] = (now - then) / seconds;
        }
    }
    time_hist[hist_idx] = now_us;
    hist_idx = (hist_idx + 1) % SPEED_WINDOW;           // move to the next oldest slot, wrap around at 20
}

// ---------- PI gains ----------
// duty = feedforward + kp * error + ki * (error added up over time), error in mm/s
// starting guesses from the step tests: 1% duty ~ 7 mm/s, so kp 0.05 turns a 20 mm/s error into 1% more duty
// change them over wifi with "kp 0.08" / "ki 0.5", see them with "show". copy good values back in here
static float kp = 0.05f;   // % duty per mm/s of error
static float ki = 0.5f;    // % duty per (mm/s of error x seconds)

// ---------- acceleration ramp ----------
// the PI doesnt chase target_cps directly, it chases a setpoint that walks toward it at most `accel` mm/s
// every second. without it, n then s (forward 200 straight to backward 200) slammed both motors into full reverse
// while they were still spinning forward: a huge current spike that browned out the esp32 on the 9V battery.
// with 1000 mm/s^2, 0 -> 200 mm/s takes 0.2 s and +200 -> -200 takes 0.4 s.
// stopping (target 0) brakes right away, EXCEPT the stop command (0 / stop) while driving straight: that ramps
// down at the same accel (ramp_stop) with the straight correction still on, then brakes once it's slow. the instant
// brake let the wheels coast different amounts: a vstep 400 stopped with the left wheel 4.5 mm ahead, so the bot
// twisted while it stopped, and it slid ~3-4 cm from 400-500 mm/s. ramped, 400 -> 0 takes 0.4 s (~8 cm).
// turns keep the instant brake, they need it to land on their count. "b" is always the instant brake.
// duty commands (d) and duty step tests (o, tune.py's step/sweep) dont go through this.
// change it over wifi with "acc 800" (mm/s^2, 0 = no ramp), "show" prints it. copy good values back in here
static float accel = 1000.0f;   // mm/s^2

// ---------- keeping the wheels even ----------
// the two wheels each have their own PI, and each one only checks its own speed against the target. the left
// wheel got a few mm ahead at every start (its table guess runs a bit high, and the I part only stops the speed
// error, it never pays back the distance it took to get there), so vstep 200 ended 5-9 mm ahead on the left:
// a visible veer to the right. so whenever both wheels are told the same speed we also watch
//   lead = how far the left wheel has rolled minus how far the right one has, since the straight drive started
// and nudge the two targets apart to cancel it: kh mm/s per mm of lead, slower on the wheel that's ahead and
// faster on the other. unlike the I part it keeps going until the distances are even again.
// change it over wifi with "kh 5" (0 = off), "show" prints it. copy good values back in here
static float kh = 5.0f;              // mm/s of correction per mm of lead
#define STRAIGHT_MAX_MM_S   40       // never nudge a wheel more than this...
#define STRAIGHT_MAX_FRAC   0.25f    // ...or more than this fraction of its speed (so a wheel cant stop or reverse)
#define STOP_FLOOR_MM_S     30       // a ramped stop brakes once the ramp is this slow (below ~10% duty the wheels stall anyway)

// the speed control runs every CONTROL_PERIOD_MS ticks, not every tick. on the original ESP32, changing a
// channel's duty waits (busy loops) until the last change has finished, and a change takes up to 2 PWM cycles
// to finish (it starts at the next cycle and finishes at the end of it): up to 6.7 ms at 300 Hz.
// changing the duty every 1 ms made motor_task wait ~3 ms per tick and the PI went wild. every 5 ms still hit
// the wait sometimes (3.7 ms ticks: both motors waiting ~1.7 ms each). 10 ms is longer than 2 cycles, so the
// last change is always done and it never waits. 100 updates a second is still 6x faster than the motor reacts
#define CONTROL_PERIOD_MS 10

static uint32_t motor_ticks;   // counts motor_task ticks since boot

static bool control_due(void)
{
    return motor_ticks % CONTROL_PERIOD_MS == 0;
}

// speed mode (ex: v 300, as opposed do duty mode d 30 30): motor_task calls speed_update every tick to hold target_cps
static struct {
    bool active;
    float target_cps[2]; // speed each wheel should hold (count/sec)
    float ramp_cps[2];   // where the ramp is right now on its way to target_cps: what the PI actually chases
    float integral[2];   // the I part, already in % duty: grows while the wheel is too slow, shrinks while too fast
    float duty[2];       // last duty sent to each motor (for the logs)
    int64_t last_us;     // when speed_update last ran, for the I part's time step. 0 = first run
    bool straight;              // both wheels have the same target: keep their distances equal (see kh)
    bool ramp_stop;             // target 0 = slow down along the ramp, then brake (instead of braking right away)
    int32_t straight_start[2];  // encoder counts when the straight drive started
} speed_ctl; // speed control

// ---------- lane centering ----------
// layered on the drive straight correction above. kh keeps the wheels' lead (left distance - right distance)
// at a target: normally 0 (straight on). when there are walls beside us, centering moves that target, i.e. it
// asks for a slightly different heading, to steer toward the middle of the lane:
//   lead_target = lead_parallel - kc * offset        (offset = how far right of the middle we are, mm)
// lead_parallel is the lead that points the bot along the walls. it starts at 0 (assume we start lined up) and
// learns slowly while there are walls (kci), so a bot that's a bit crooked to the walls gets fixed for good.
// no walls (open floor, an intersection, testing) = offset unknown, so the target just stays at lead_parallel:
// the encoders keep going the way the walls pointed. so it never needs walls, and drives the same as before
// on open ground. the sensors are right above the axle, so they only see an offset, not an angle: the angle
// comes from the encoder lead (clean, every 1 ms) instead of from differencing noisy ToF readings.
// a side counts as a wall when its reading is good, under WALL_MAX_MM, and steady for WALL_CONFIRM readings in
// a row (a jump of more than WALL_JUMP_MM, like a wall edge or a seam, starts the count again). it's dropped
// as soon as it isnt. both walls: offset = (left - right) / 2. one wall: compare it to center_side_mm, the
// reading a wall gives when we're centered, which is learned whenever both walls are there.
// "center on" / "center off", "kc 0.5", "kci 0.2", "center" prints them and what it sees
#define GUARD_STALE_US     100000   // ToF reading older than this = treat it like a missing sensor (guard too)
#define WALL_MAX_MM        80       // closer than this = a wall beside us (centered reads ~15-20, next lane is >178)
#define WALL_CONFIRM       6        // new readings in a row before a wall counts (tof task posts every 10 ms)
#define WALL_JUMP_MM       15       // a reading that moves more than this since the last one restarts the count
#define CENTER_MAX_LEAD_MM 8.0f     // most the centering may tilt the lead target (8 mm = 3.3 deg)

static bool center_on = true;
static float kc = 0.5f;      // mm of lead per mm off center. at 400 mm/s it closes an offset with a ~0.7 s time constant
static float kci = 0.2f;     // how fast lead_parallel learns, mm of lead per (mm off center x s)
static float center_side_mm = (LANE_MM - TOF_SIDE_SPAN_MM) / 2;   // what each wall reads centered (~20), learned

static tof_data_t tof_now;   // newest ToF reading, motor_task updates it every tick
static bool tof_have;

static struct {
    float lead_parallel;          // the lead that points along the walls
    float lead_target;            // what kh holds the lead at right now
    float offset;                 // last offset from the walls, mm, + = right of center (for "center")
    int64_t last_t_us;            // ToF reading we already looked at
    int count[2];                 // [0] left, [1] right: steady readings in a row
    uint16_t last_mm[2];
    bool wall[2];
} center;

static void center_reset(void)
{
    center.lead_parallel = 0;
    center.lead_target = 0;
    center.count[0] = center.count[1] = 0;
    center.wall[0] = center.wall[1] = false;
}

// once per speed_update while driving straight: updates the walls and center.lead_target
static void center_update(float dt)
{
    if (!center_on) {
        center.lead_target = center.lead_parallel;
        return;
    }

    // look at each new ToF reading once
    bool fresh = tof_have && esp_timer_get_time() - tof_now.t_us < GUARD_STALE_US;
    if (fresh && tof_now.t_us != center.last_t_us) {
        center.last_t_us = tof_now.t_us;
        const int sensors[2] = {TOF_LEFT, TOF_RIGHT};
        for (int i = 0; i < 2; i++) {
            int s = sensors[i];
            uint16_t mm = tof_now.mm[s];
            if (tof_now.state[s] != TOF_OK || mm >= WALL_MAX_MM) {
                center.count[i] = 0;
                center.wall[i] = false;
                continue;
            }
            int jump = (int)mm - (int)center.last_mm[i];
            center.count[i] = (center.count[i] > 0 && abs(jump) > WALL_JUMP_MM) ? 0 : center.count[i] + 1;
            center.last_mm[i] = mm;
            center.wall[i] = center.count[i] >= WALL_CONFIRM;
        }
    } else if (!fresh) {
        center.wall[0] = center.wall[1] = false;
    }

    float left = center.last_mm[0], right = center.last_mm[1];
    bool have_offset = true;
    if (center.wall[0] && center.wall[1]) {
        center.offset = (left - right) / 2;
        // both walls: learn what one wall reads when centered (slowly, ~1 s)
        center_side_mm += ((left + right) / 2 - center_side_mm) * fminf(1.0f, dt);
    } else if (center.wall[0]) {
        center.offset = left - center_side_mm;
    } else if (center.wall[1]) {
        center.offset = center_side_mm - right;
    } else {
        have_offset = false;
    }

    if (!have_offset) {
        center.lead_target = center.lead_parallel;   // no walls: keep the heading the walls gave us
        return;
    }
    center.lead_parallel -= kci * center.offset * dt;
    float tilt = -kc * center.offset;
    if (tilt > CENTER_MAX_LEAD_MM) tilt = CENTER_MAX_LEAD_MM;
    if (tilt < -CENTER_MAX_LEAD_MM) tilt = -CENTER_MAX_LEAD_MM;
    center.lead_target = center.lead_parallel + tilt;
}

// start keeping the wheels even from here (called when a straight drive starts or changes direction)
static void straight_begin(void)
{
    speed_ctl.straight = true;
    speed_ctl.straight_start[ENC_LEFT] = encoder_count(ENC_LEFT);
    speed_ctl.straight_start[ENC_RIGHT] = encoder_count(ENC_RIGHT);
    center_reset();
}

// left distance minus right distance since straight_begin, in mm, positive = left is ahead going forward
// (going backward it's flipped, so positive still means the left wheel has gone further)
static float straight_lead_mm(void)
{
    int32_t left = encoder_count(ENC_LEFT) - speed_ctl.straight_start[ENC_LEFT];
    int32_t right = encoder_count(ENC_RIGHT) - speed_ctl.straight_start[ENC_RIGHT];
    // which way we're going: the target, or while a ramped stop slows down to 0, the ramp
    float v = speed_ctl.target_cps[ENC_LEFT] != 0 ? speed_ctl.target_cps[ENC_LEFT] : speed_ctl.ramp_cps[ENC_LEFT];
    float dir = v < 0 ? -1.0f : 1.0f;
    return (left - right) * MM_PER_COUNT * dir;
}

// resets the I part, and makes the next speed_update start the ramp from however fast the wheels are really
// going (0 from a stop, the current speed when a running drive reverses)
static void speed_reset_integral(void)
{
    speed_ctl.integral[ENC_LEFT] = 0;
    speed_ctl.integral[ENC_RIGHT] = 0;
    speed_ctl.last_us = 0;
}

static void speed_update(void)
{
    // real time since the last update (normally CONTROL_PERIOD_MS). capped so a long pause cant dump a huge
    // amount into the I part at once
    int64_t now_us = esp_timer_get_time();
    bool first_run = speed_ctl.last_us == 0;
    float dt = first_run ? CONTROL_PERIOD_MS / 1000.0f : (now_us - speed_ctl.last_us) / 1000000.0f;
    if (dt > 0.05f) dt = 0.05f;
    speed_ctl.last_us = now_us;

    // most the ramp may move this update, in counts/s. accel 0 = no ramp
    float max_step = accel > 0 ? mm_s_to_cps(accel) * dt : INFINITY;

    // driving straight: how much to slow the wheel that's ahead (and speed up the other), mm/s
    // (with walls beside us the centering moves the lead it aims for, see center_update)
    float nudge_mm_s = 0;
    if (speed_ctl.straight) {
        center_update(dt);
        nudge_mm_s = kh * (straight_lead_mm() - center.lead_target);
    }

    for (int side = 0; side < 2; side++) {
        // target 0 = brake and forget any built up correction (a ramped stop brakes once its ramp gets slow, below)
        if (speed_ctl.target_cps[side] == 0 && (!speed_ctl.ramp_stop || speed_ctl.ramp_cps[side] == 0)) {
            speed_ctl.ramp_cps[side] = 0;
            speed_ctl.integral[side] = 0;
            speed_ctl.duty[side] = 0;
            set_motor(side, 0);
            continue;
        }

        // move the ramp toward the target, starting from the real speed on a fresh start
        float before = first_run ? measured_cps[side] : speed_ctl.ramp_cps[side];
        float diff = speed_ctl.target_cps[side] - before;
        if (diff > max_step) diff = max_step;
        if (diff < -max_step) diff = -max_step;
        float target = before + diff;
        speed_ctl.ramp_cps[side] = target;

        // ramped stop: slow enough now, brake for the rest (next update sees ramp 0 and keeps it braked)
        if (speed_ctl.target_cps[side] == 0 && fabsf(target) * MM_PER_COUNT < STOP_FLOOR_MM_S) {
            speed_ctl.ramp_cps[side] = 0;
            speed_ctl.integral[side] = 0;
            speed_ctl.duty[side] = 0;
            set_motor(side, 0);
            continue;
        }

        // the ramp just went through zero (reversing): the correction built up going one way is wrong the other way
        if ((target < 0 && before >= 0) || (target > 0 && before <= 0)) {
            speed_ctl.integral[side] = 0;
        }

        // driving straight: move this wheel's goal off the ramp by the nudge (left ahead = left slower, right faster),
        // capped so it stays a small change. the ramp itself (and the "ramping" check below) dont change
        float goal = target;
        if (nudge_mm_s != 0) {
            float cap = fminf(STRAIGHT_MAX_MM_S, STRAIGHT_MAX_FRAC * fabsf(target) * MM_PER_COUNT);
            float n = fmaxf(-cap, fminf(cap, nudge_mm_s));
            float dir = target < 0 ? -1.0f : 1.0f;
            goal += mm_s_to_cps(side == ENC_LEFT ? -n : n) * dir;
        }

        float error = (goal - measured_cps[side]) * MM_PER_COUNT;     // mm/s, positive = too slow (forward)
        float ff = ff_duty(side, goal);                                 // feedforward: the table's guess
        float p = kp * error;                                           // P: push harder the further off we are
        float duty = ff + p + speed_ctl.integral[side];

        // anti windup: only let the I part grow if the duty isnt already maxed out in that direction.
        // otherwise it keeps growing while the motor cant go any faster, and overshoots badly later
        bool maxed_out = (duty >= 100 && error > 0) || (duty <= -100 && error < 0);
        // and hold it while the ramp is still moving. the wheels always trail the ramp by ~70 ms (how fast the
        // motor can speed up), so the I part saw "too slow" the whole ramp and piled up ~6% extra duty: vstep 200
        // overshot to 222 mm/s and took ~1 s to come back down. the table + P carry the ramp, the I part only fixes
        // the small error left once the speed is steady. it keeps what it already had, it just doesnt add to it
        bool ramping = target != speed_ctl.target_cps[side];
        if (!maxed_out && !ramping) {
            speed_ctl.integral[side] += ki * error * dt;
        }

        if (duty > 100) duty = 100;
        if (duty < -100) duty = -100;
        speed_ctl.duty[side] = duty;
        set_motor(side, duty);
    }
}

// longest one motor_task tick has taken since the last step test started, in microseconds
// if a tick ever takes over 1 ms the task never sleeps, the imu task and IDLE1 starve and the watchdog reboots us
static int64_t loop_us_max; //basically just for debugging, doesn't really control motor functionality

// step tests for tune.py: brake for STEP_PRE_MS, run both wheels for duration_ms, then brake for STEP_POST_MS
//   duty step  (o): fixed duty. every STEP_LOG_MS sends "log <t_ms> <duty%> <left counts/s> <right counts/s>"
//   speed step (p): speed mode at a target. sends "log <t_ms> <target mm/s> <left mm/s> <right mm/s>"
// and "log done" at the end
#define STEP_PRE_MS   200   // motors stay braked for 200 ms before the run starts, to make sure wheels are fully stopped
#define STEP_POST_MS  800   // after the run, logging goes on this long: duty steps brake, speed steps do the ramped
                            // stop (500 -> 0 takes 0.5 s at 1000 mm/s^2) so tune.py shows how it stops
#define STEP_LOG_MS   20    // 50 Hz, one speed sample per log line

static struct { // state of the test that's currently running (duty or step)
    bool active;            // step
    bool speed;             // true = speed step, false = duty step (vstep)
    int value;              // duty % for a duty step, target mm/s for a speed step
    uint32_t duration_ms;
    uint32_t t_ms;          // ms since the test started, counted by motor_task's 1 ms ticks
    int32_t last_count[2];  // encoder counts at the last log line
} step;


// for both vstep and step
static void step_start(bool speed, int value, int duration_ms)
{
    speed_ctl.ramp_stop = false;
    if (duration_ms < 100) duration_ms = 100; //clamp
    if (duration_ms > 10000) duration_ms = 10000;

    speed_ctl.active = false;
    speed_reset_integral();   // start the speed test with no leftover correction
    straight_begin();         // same target on both wheels: keep them even (only used by speed steps)
    motors_stop();
    motors_enable(true);
    step.active = true;
    step.speed = speed;
    step.value = value;
    step.duration_ms = duration_ms;
    step.t_ms = 0;
    step.last_count[ENC_LEFT] = encoder_count(ENC_LEFT);
    step.last_count[ENC_RIGHT] = encoder_count(ENC_RIGHT);
    loop_us_max = 0;
}

// runs once per motor_task tick while a step test is going
static void step_update(void)
{
    step.t_ms++;
    uint32_t t = step.t_ms;
    uint32_t run_end = STEP_PRE_MS + step.duration_ms;
    bool running = t > STEP_PRE_MS && t <= run_end;

    if (running && step.speed) { // speed test: run the speed control every CONTROL_PERIOD_MS of the run
        speed_ctl.target_cps[ENC_LEFT] = mm_s_to_cps(step.value);
        speed_ctl.target_cps[ENC_RIGHT] = mm_s_to_cps(step.value);
        if (control_due()) {
            speed_update();
        }
    } else if (t == STEP_PRE_MS + 1) { // duty test (step) only once
        // if it's the ms after the pre phase, moment run should start
        set_motor(ENC_LEFT, step.value);
        set_motor(ENC_RIGHT, step.value);
    }
    if (t == run_end + 1) {
        if (step.speed) {
            // the same ramped stop as the stop command while driving straight
            speed_ctl.target_cps[ENC_LEFT] = 0;
            speed_ctl.target_cps[ENC_RIGHT] = 0;
            speed_ctl.ramp_stop = true;
        } else {
            motors_stop();
        }
    }
    if (step.speed && t > run_end && control_due()) {
        speed_update();
    }

    if (t % STEP_LOG_MS == 0) {
        // same ~20 ms real time speed the PI uses, so the plot shows exactly what the controller saw
        long left_speed = lroundf(measured_cps[ENC_LEFT]);
        long right_speed = lroundf(measured_cps[ENC_RIGHT]);

        if (step.speed) {
            left_speed = lroundf(left_speed * MM_PER_COUNT);
            right_speed = lroundf(right_speed * MM_PER_COUNT);
        }

        char msg[MSG_LEN];
        if (step.speed) {
            // speed tests also send the duty the controller chose, so tune.py can show the PI working
            bool started = t > STEP_PRE_MS;   // includes the ramped stop after the run
            float left_duty = started ? speed_ctl.duty[ENC_LEFT] : 0;
            float right_duty = started ? speed_ctl.duty[ENC_RIGHT] : 0;
            // the target column is the ramped setpoint (what the PI is really chasing), not the final value
            long setpoint = started ? lroundf(speed_ctl.ramp_cps[ENC_LEFT] * MM_PER_COUNT) : 0;
            // and how far the left wheel is ahead of the right since the test started, in mm
            int32_t left_counts = encoder_count(ENC_LEFT) - step.last_count[ENC_LEFT];
            int32_t right_counts = encoder_count(ENC_RIGHT) - step.last_count[ENC_RIGHT];
            float lead_mm = (left_counts - right_counts) * MM_PER_COUNT;
            // then the raw data for recording a run: encoder counts since the test started, and the 4 ToF distances
            // (front right back left, mm with the offsets taken off, -1 = no reading: far, bad, lost or stale)
            int tof_mm[NUM_TOF];
            bool fresh = tof_have && esp_timer_get_time() - tof_now.t_us < GUARD_STALE_US;
            for (int i = 0; i < NUM_TOF; i++) {
                tof_mm[i] = (fresh && tof_now.state[i] == TOF_OK) ? tof_now.mm[i] : -1;
            }
            snprintf(msg, sizeof(msg), "log %lu %ld %ld %ld %.1f %.1f %.1f %ld %ld %d %d %d %d", (unsigned long)t,
                     setpoint, left_speed, right_speed, left_duty, right_duty, lead_mm, (long)left_counts,
                     (long)right_counts, tof_mm[TOF_FRONT], tof_mm[TOF_RIGHT], tof_mm[TOF_BACK], tof_mm[TOF_LEFT]);
        } else {
            snprintf(msg, sizeof(msg), "log %lu %d %ld %ld", (unsigned long)t, running ? step.value : 0, left_speed, right_speed);
        }
        comms_send(msg);
    }

    if (t >= run_end + STEP_POST_MS) {
        step.active = false;
        motors_stop();   // the ramped stop is done by now, make sure
        char msg[MSG_LEN];
        snprintf(msg, sizeof(msg), "slowest motor loop during the test: %ld us (has to stay under 1000)", (long)loop_us_max);
        comms_send(msg);
        comms_send("log done");
    }
}

// ---------- driving straight ----------
// both wheels at the same speed with the PI (negative = backward). was_driving = speed mode was already on,
// so the I part is kept unless the wheels change direction (same idea as the v command)
static void drive_straight(float mm_s, bool was_driving)
{
    float cps = mm_s_to_cps(mm_s);
    bool flipped = (cps * speed_ctl.target_cps[ENC_LEFT] < 0) || (cps * speed_ctl.target_cps[ENC_RIGHT] < 0);
    if (!was_driving || flipped) {
        speed_reset_integral();
    }
    speed_ctl.target_cps[ENC_LEFT] = cps;
    speed_ctl.target_cps[ENC_RIGHT] = cps;
    speed_ctl.ramp_stop = false;
    // keep the same reference while it carries on the same way, start a fresh one otherwise
    if (!was_driving || flipped || !speed_ctl.straight) {
        straight_begin();
    }
    speed_ctl.active = true;   // motor_task's next control tick starts driving
    motors_enable(true);
}

// ---------- turning in place ----------
// tcw 90 / tccw 90: spin in place by that many degrees, then brake.
// in a spin each wheel rolls along a circle whose diameter is the track width, so for an angle
// each wheel has to roll (angle / 360) x pi x TRACK_WIDTH_MM. 90 deg = ~120 mm = ~1020 counts per wheel.
// it runs the normal speed control (one wheel forward, one backward) and checks the counts every 1 ms tick.
// each wheel brakes on its own once it's done, then once both have stopped rolling it reports the real angle
// so we can tune TRACK_WIDTH_MM and TURN_COAST_COUNTS
#define TURN_SPEED_MM_S    100   // wheel speed while turning (tcw 90 150 to try a different one)
#define DRIVE_SPEED_MM_S   400   // straight-line speed for n/s/e/w. 12/4 vsteps: 400 holds at ~54% duty, 500 at ~71%
                                 // (too little headroom once the battery drains). was 200 (barely faster than the ghosts)
#define TURN_COAST_COUNTS  23    // brake this many counts early to make up for coasting. 0 gave +22..+24 past target at 100 mm/s
#define TURN_SETTLE_MS     300   // after braking, wait at most this long for the wheels to stop before reporting

static struct {
    bool active;
    bool braking;            // both wheels reached their target and are braked, waiting to settle
    int dir[2];              // +1 = this wheel goes forward, -1 = backward (cw: left +1, right -1)
    float degrees;           // what was asked for (for the report)
    int32_t start_count[2];  // encoder counts when the turn started
    int32_t target_counts;   // how far each wheel has to roll, in counts
    bool done[2];            // this wheel reached its target and is braked
    uint32_t settle_ms;      // ms since both wheels braked
    bool then_drive;         // n/s/e/w turn: drive forward at DRIVE_SPEED_MM_S once it's done (tcw/tccw just stop)
} turn;

static void turn_start(bool clockwise, float degrees, float speed_mm_s)
{
    if (degrees < 0) degrees = -degrees;
    if (degrees > 3600) degrees = 3600;
    if (speed_mm_s <= 0) speed_mm_s = TURN_SPEED_MM_S;

    // clockwise seen from above = left wheel forward, right wheel backward
    turn.dir[ENC_LEFT] = clockwise ? 1 : -1;
    turn.dir[ENC_RIGHT] = clockwise ? -1 : 1;
    turn.degrees = degrees;
    float wheel_mm = degrees / 360.0f * 3.14159265f * TRACK_WIDTH_MM;
    turn.target_counts = (int32_t)lroundf(wheel_mm / MM_PER_COUNT) - TURN_COAST_COUNTS;
    turn.start_count[ENC_LEFT] = encoder_count(ENC_LEFT);
    turn.start_count[ENC_RIGHT] = encoder_count(ENC_RIGHT);
    turn.done[ENC_LEFT] = turn.done[ENC_RIGHT] = turn.target_counts <= 0;
    turn.braking = false;
    turn.settle_ms = 0;
    turn.then_drive = false;   // the n/s/e/w code sets it after calling this
    turn.active = true;

    speed_reset_integral();
    speed_ctl.straight = false;   // the wheels go opposite ways, the turn keeps its own count
    speed_ctl.ramp_stop = false;  // and brakes each wheel instantly on its count
    for (int side = 0; side < 2; side++) {
        speed_ctl.target_cps[side] = turn.done[side] ? 0 : turn.dir[side] * mm_s_to_cps(speed_mm_s);
    }
    speed_ctl.active = true;
    motors_enable(true);
}

// runs every motor_task tick while turning (the speed control itself still runs every CONTROL_PERIOD_MS)
static void turn_update(void)
{
    int32_t moved[2];   // how far each wheel has rolled in its own turning direction, in counts
    for (int side = 0; side < 2; side++) {
        moved[side] = (encoder_count(side) - turn.start_count[side]) * turn.dir[side];
        if (!turn.done[side] && moved[side] >= turn.target_counts) {
            // this wheel is there: brake it right now instead of waiting for the next control tick
            turn.done[side] = true;
            speed_ctl.target_cps[side] = 0;
            speed_ctl.integral[side] = 0;
            set_motor(side, 0);
        }
    }

    if (!(turn.done[ENC_LEFT] && turn.done[ENC_RIGHT])) {
        return;
    }

    // both braked. wait until they've actually stopped rolling so the report includes the coast
    turn.braking = true;
    turn.settle_ms++;
    bool stopped = fabsf(measured_cps[ENC_LEFT]) < 20 && fabsf(measured_cps[ENC_RIGHT]) < 20;
    if (!stopped && turn.settle_ms < TURN_SETTLE_MS) {
        return;
    }

    turn.active = false;
    speed_ctl.active = false;
    motors_stop();

    // real angle from what the wheels actually rolled (average of the two)
    float avg_counts = (moved[ENC_LEFT] + moved[ENC_RIGHT]) / 2.0f;
    float actual_deg = avg_counts * MM_PER_COUNT / (3.14159265f * TRACK_WIDTH_MM) * 360.0f;
    int32_t coast = lroundf(avg_counts) - (turn.target_counts + TURN_COAST_COUNTS);
    char msg[MSG_LEN];
    snprintf(msg, sizeof(msg), "turn done: asked %.1f deg, wheels say %.1f deg (L=%ld R=%ld counts, %+ld past target)",
             turn.degrees, actual_deg, (long)moved[ENC_LEFT], (long)moved[ENC_RIGHT], (long)coast);
    comms_send(msg);

    // the turn was the first half of an n/s/e/w command: now drive off the way we're facing
    if (turn.then_drive) {
        drive_straight(DRIVE_SPEED_MM_S, false);
    }
}

// ---------- collision guard ----------
// every motor_task tick (1 ms): if both wheels are rolling the same way, look at the ToF sensor on that end
// (front going forward, back going backward). if the wall/object is closer than the bot needs to stop, brake right
// away (the instant brake, it stops shortest) and drop whatever was running: drive, v, d, step tests.
// not during turns (spinning in place sweeps walls past the sensors). it trips once and stays quiet until the next
// command, so the bot can always be driven away (or toward it again, which trips it again).
// how far it needs = what it covers before the brake even starts + the braking distance + a margin:
//   v * GUARD_LATENCY_S + v^2 / (2 * GUARD_BRAKE_MM_S2) + GUARD_MARGIN_MM
// the latency is the sensor (20 ms budget, read every 10 ms). the brake: vstep 400/500 stopped in ~150-180 ms
// (~2700 mm/s^2), 2000 leaves room for a worse floor. 400 mm/s -> trips at ~82 mm, 100 mm/s -> ~35 mm.
// a sensor that isnt answering (unplugged, lost) doesnt stop the bot: it warns once and drives without the guard.
// "guard off" / "guard on" (doesnt stop the motors), "show" prints it
#define GUARD_LATENCY_S      0.03f
#define GUARD_BRAKE_MM_S2    2000.0f
#define GUARD_MARGIN_MM      30.0f
#define GUARD_MIN_MM_S       20.0f    // slower than this (both wheels) = not driving, dont check

static bool guard_on = true;
static bool guard_tripped;           // already braked for this command, stay quiet until the next one
static bool guard_warned[NUM_TOF];   // already said this sensor is missing (says it again once it comes back)

static void guard_check(const tof_data_t *tof, bool have_tof)
{
    if (!guard_on || guard_tripped || turn.active) {
        return;
    }

    // which way are we rolling? both wheels the same way and not crawling
    float left = measured_cps[ENC_LEFT] * MM_PER_COUNT;
    float right = measured_cps[ENC_RIGHT] * MM_PER_COUNT;
    int sensor;
    if (left > GUARD_MIN_MM_S && right > GUARD_MIN_MM_S) {
        sensor = TOF_FRONT;
    } else if (left < -GUARD_MIN_MM_S && right < -GUARD_MIN_MM_S) {
        sensor = TOF_BACK;
    } else {
        return;
    }
    float v = fabsf(left + right) / 2;

    char msg[MSG_LEN];
    bool fresh = have_tof && esp_timer_get_time() - tof->t_us < GUARD_STALE_US;
    tof_state_t state = fresh ? tof->state[sensor] : TOF_LOST;
    if (state == TOF_LOST || state == TOF_WAITING) {
        if (!guard_warned[sensor]) {
            guard_warned[sensor] = true;
            snprintf(msg, sizeof(msg), "guard: %s sensor isnt reading, driving without it",
                     sensor == TOF_FRONT ? "front" : "back");
            comms_send(msg);
        }
        return;
    }
    guard_warned[sensor] = false;
    if (state != TOF_OK) {
        return;   // TOF_FAR = nothing in range, TOF_BAD = no trustworthy reading this time
    }

    float need_mm = v * GUARD_LATENCY_S + v * v / (2 * GUARD_BRAKE_MM_S2) + GUARD_MARGIN_MM;
    if (tof->mm[sensor] >= need_mm) {
        return;
    }

    // too close: brake now and drop whatever was driving
    step.active = false;
    turn.active = false;
    speed_ctl.active = false;
    speed_ctl.ramp_stop = false;
    motors_stop();
    guard_tripped = true;
    snprintf(msg, sizeof(msg), "guard: stopped, something %u mm %s at %.0f mm/s (needed %.0f mm)",
             (unsigned)tof->mm[sensor], sensor == TOF_FRONT ? "ahead" : "behind", v, need_mm);
    comms_send(msg);
}

// commands from console.py, same as the arduino version. one number = both wheels, two = left right
//   d <duty%>          open loop duty, -100..100 (turns the motors back on if x turned them off)
//   0 or stop          stop (s is south now). driving straight it slows down along the ramp first, else brakes now
//   b                  brake right now, always
//   n / s / e / w      go that way on the board at DRIVE_SPEED_MM_S, turning 90 first if needed (opposite = reverse)
//   x                  master off, EN low so the motors coast
//   v <mm/s>           drive at a speed using the feedforward table (one number = both wheels, two = left right)
//   o <duty%> <ms>     duty step test for tune.py (any other command cancels it)
//   p <mm/s> <ms>      speed step test for tune.py's vstep
//   tcw <deg> [mm/s]   turn clockwise in place by deg degrees, then brake (default 100 mm/s wheel speed)
//   tccw <deg> [mm/s]  same, counter clockwise
//   kp <x>, ki <x>     set a PI gain (doesnt stop the motors)
//   kh <x>             set the drive straight gain (0 = off, doesnt stop the motors)
//   acc <mm/s^2>       set the speed ramp (0 = no ramp, doesnt stop the motors)
//   center [on / off]  lane centering with the side ToFs (no walls = no effect). alone it prints what it sees
//   kc <x>, kci <x>    centering gains (0 = off), dont stop the motors
//   guard on / off     collision guard (brakes if something's too close ahead/behind), doesnt stop the motors
//   face n/e/s/w       call the way it points now that direction (doesnt move). face alone says which way
//   show               reply with the PI gains, kh, the ramp and the guard
static void handle_command(const char *cmd)
{
    char reply[MSG_LEN];

    // gain commands first: they only change a number, so they dont stop whatever is running.
    // "show" is checked here, before anything that looks at the first letter alone
    float gain;
    if (strncmp(cmd, "kp", 2) == 0 || strncmp(cmd, "ki", 2) == 0) {
        if (sscanf(cmd + 2, "%f", &gain) == 1 && gain >= 0) {
            if (cmd[1] == 'p') {
                kp = gain;
            } else {
                ki = gain;
            }
            snprintf(reply, sizeof(reply), "kp %.4f  ki %.4f", kp, ki);
        } else {
            snprintf(reply, sizeof(reply), "usage: kp 0.05  or  ki 0.5  (0 or more)");
        }
        comms_send(reply);
        return;
    }
    if (strncmp(cmd, "kh", 2) == 0) {
        if (sscanf(cmd + 2, "%f", &gain) == 1 && gain >= 0) {
            kh = gain;
            snprintf(reply, sizeof(reply), "kh %.2f", kh);
        } else {
            snprintf(reply, sizeof(reply), "usage: kh 5  (mm/s per mm the wheels are apart, 0 = off)");
        }
        comms_send(reply);
        return;
    }
    if (strncmp(cmd, "kci", 3) == 0 || (strncmp(cmd, "kc", 2) == 0 && cmd[2] == ' ')) {
        bool integ = cmd[2] == 'i';
        if (sscanf(cmd + (integ ? 3 : 2), "%f", &gain) == 1 && gain >= 0) {
            if (integ) kci = gain; else kc = gain;
            snprintf(reply, sizeof(reply), "kc %.2f  kci %.2f", kc, kci);
        } else {
            snprintf(reply, sizeof(reply), "usage: kc 0.5  or  kci 0.2  (0 = off)");
        }
        comms_send(reply);
        return;
    }
    if (strncmp(cmd, "center", 6) == 0) {
        if (strcmp(cmd + 6, " on") == 0) {
            center_on = true;
        } else if (strcmp(cmd + 6, " off") == 0) {
            center_on = false;
        }
        // short enough for MSG_LEN: walls seen, offset (+ = right of center), what a wall reads centered, lead target
        snprintf(reply, sizeof(reply), "center %s kc %.2f kci %.2f | walls L:%c R:%c off %+.1f mm, wall@ctr %.1f | "
                 "lead tgt %+.1f par %+.1f", center_on ? "on" : "off", kc, kci, center.wall[0] ? 'y' : 'n',
                 center.wall[1] ? 'y' : 'n', center.offset, center_side_mm, center.lead_target, center.lead_parallel);
        comms_send(reply);
        return;
    }
    if (strncmp(cmd, "guard", 5) == 0) {
        if (strcmp(cmd + 5, " on") == 0) {
            guard_on = true;
        } else if (strcmp(cmd + 5, " off") == 0) {
            guard_on = false;
        }
        snprintf(reply, sizeof(reply), "guard %s  (usage: guard on / guard off)", guard_on ? "on" : "off");
        comms_send(reply);
        return;
    }
    if (strncmp(cmd, "acc", 3) == 0) {
        if (sscanf(cmd + 3, "%f", &gain) == 1 && gain >= 0) {
            accel = gain;
            snprintf(reply, sizeof(reply), "acc %.0f mm/s^2", accel);
        } else {
            snprintf(reply, sizeof(reply), "usage: acc 1000  (mm/s^2, 0 = no ramp)");
        }
        comms_send(reply);
        return;
    }
    // face n/e/s/w: call whichever way the robot points right now that direction. only changes the label, the
    // motors dont move, so it's safe mid-run. use it after tcw/tccw, picking the bot up, or an interrupted turn.
    // "face" alone just says which way it thinks it's facing
    if (strncmp(cmd, "face", 4) == 0) {
        const char *dirs = "nesw";
        const char *hit = (cmd[4] == ' ' && cmd[5] != '\0' && cmd[6] == '\0') ? strchr(dirs, cmd[5]) : NULL;
        if (hit) {
            facing = (dir_t)(hit - dirs);
            snprintf(reply, sizeof(reply), "facing %c now", "NESW"[facing]);
        } else if (cmd[4] == '\0') {
            snprintf(reply, sizeof(reply), "facing %c", "NESW"[facing]);
        } else {
            snprintf(reply, sizeof(reply), "usage: face n  (or e / s / w). face alone says which way it's facing");
        }
        comms_send(reply);
        return;
    }
    if (strcmp(cmd, "show") == 0) {
        snprintf(reply, sizeof(reply), "kp %.4f  ki %.4f  kh %.2f  acc %.0f mm/s^2  guard %s", kp, ki, kh, accel,
                 guard_on ? "on" : "off");
        comms_send(reply);
        return;
    }

    // a new command always takes over from a step test, turn or speed mode that's still running,
    // and re-arms the collision guard
    guard_tripped = false;
    bool was_speed_mode = speed_ctl.active && !turn.active;
    step.active = false;
    turn.active = false;
    speed_ctl.active = false;

    // tcw / tccw (checked before the one letter commands so "tcw" isnt read as something else)
    bool cw = strncmp(cmd, "tcw", 3) == 0;
    bool ccw = strncmp(cmd, "tccw", 4) == 0;
    if (cw || ccw) {
        float degrees = 0, speed_mm_s = 0;
        if (sscanf(cmd + (cw ? 3 : 4), "%f %f", &degrees, &speed_mm_s) >= 1) {
            turn_start(cw, degrees, speed_mm_s);
            snprintf(reply, sizeof(reply), "turning %s %.1f deg (%ld counts per wheel)", cw ? "cw" : "ccw",
                     turn.degrees, (long)turn.target_counts);
        } else {
            motors_stop();
            snprintf(reply, sizeof(reply), "usage: tcw 90  or  tccw 90  (optional wheel speed: tcw 90 150)");
        }
        comms_send(reply);
        return;
    }

    // n / s / e / w: only counts when the whole command is that one letter, so "stop" isnt read as south
    dir_t want = NO_DIR;
    if (cmd[1] == '\0') {
        switch (cmd[0]) {
            case 'n': want = NORTH; break;
            case 'e': want = EAST;  break;
            case 's': want = SOUTH; break;
            case 'w': want = WEST;  break;
            default:  break;
        }
    }
    if (want != NO_DIR) {
        // how many 90 deg cw steps from where we face to where we want to go, wrapped into 0..3
        int diff = ((want - facing) % 4 + 4) % 4;
        if (diff == 0) {
            // already facing it
            drive_straight(DRIVE_SPEED_MM_S, was_speed_mode);
            snprintf(reply, sizeof(reply), "going %c: forward (facing %c)", "NESW"[want], "NESW"[facing]);
        } else if (diff == 2) {
            // it's right behind us: reverse instead of turning 180. facing does NOT change, the front still points
            // the same way, we're just rolling backward
            drive_straight(-DRIVE_SPEED_MM_S, was_speed_mode);
            snprintf(reply, sizeof(reply), "going %c: backward (facing %c)", "NESW"[want], "NESW"[facing]);
        } else {
            // diff 1 = it's 90 cw of us, diff 3 = 90 ccw. turn, then turn_update drives forward when it's done
            bool clockwise = diff == 1;
            turn_start(clockwise, 90, 0);
            turn.then_drive = true;
            // set now rather than when the turn ends so the next command is worked out from the new way.
            // TODO: if another command interrupts the turn half way, the bot is really pointing somewhere in between
            facing = want;
            snprintf(reply, sizeof(reply), "going %c: turning %s 90 then forward (facing %c)", "NESW"[want],
                     clockwise ? "cw" : "ccw", "NESW"[facing]);
        }
        comms_send(reply);
        return;
    }

    int left = 0, right = 0;
    int n = sscanf(cmd + 1, "%d %d", &left, &right); // n = numbers in the command

    if ((cmd[0] == 'o' || cmd[0] == 'p') && n >= 1) {
        bool speed = cmd[0] == 'p';
        int duration_ms = (n == 2) ? right : 1000;
        step_start(speed, left, duration_ms);
        snprintf(reply, sizeof(reply), "step test: %d %s for %d ms", left, speed ? "mm/s" : "%", duration_ms);
        comms_send(reply);
        return;
    }

    if (n == 1) right = left;

    if (cmd[0] == 'v' && n >= 1) {
        float new_left = mm_s_to_cps(left);
        float new_right = mm_s_to_cps(right);

        // keep the I part when just changing speed (it's mostly correcting battery/friction, still useful).
        // start it fresh when speed mode was off or a wheel changes direction
        bool flipped = (new_left * speed_ctl.target_cps[ENC_LEFT] < 0) || (new_right * speed_ctl.target_cps[ENC_RIGHT] < 0);
        if (!was_speed_mode || flipped) {
            speed_reset_integral();
        }

        // same speed on both wheels = drive straight (keep the reference if it was already going straight that way)
        bool was_straight = was_speed_mode && speed_ctl.straight && !flipped;
        speed_ctl.target_cps[ENC_LEFT] = new_left;
        speed_ctl.target_cps[ENC_RIGHT] = new_right;
        speed_ctl.ramp_stop = false;   // v 0 still brakes right away
        if (left != right || left == 0) {
            speed_ctl.straight = false;
        } else if (!was_straight) {
            straight_begin();
        }
        speed_ctl.active = true;   // motor_task's next control tick (within 5 ms) starts driving
        motors_enable(true);
        snprintf(reply, sizeof(reply), "speed set to L=%d R=%d mm/s (starting duty L=%.1f%% R=%.1f%%)", left, right,
                 ff_duty(ENC_LEFT, speed_ctl.target_cps[ENC_LEFT]), ff_duty(ENC_RIGHT, speed_ctl.target_cps[ENC_RIGHT]));
    } else if (cmd[0] == 'd' && n >= 1) {
        set_motor(ENC_LEFT, left);
        set_motor(ENC_RIGHT, right);
        motors_enable(true);
        snprintf(reply, sizeof(reply), "duty set to L=%d%% R=%d%%", left, right);
    } else if ((cmd[0] == '0' || strcmp(cmd, "stop") == 0) && was_speed_mode && speed_ctl.straight) {
        // driving straight: slow down along the ramp with the straight correction on, then brake (see accel)
        speed_ctl.target_cps[ENC_LEFT] = 0;
        speed_ctl.target_cps[ENC_RIGHT] = 0;
        speed_ctl.ramp_stop = true;
        speed_ctl.active = true;
        snprintf(reply, sizeof(reply), "stopping (ramped)");
    } else if (cmd[0] == '0' || strcmp(cmd, "stop") == 0 || strcmp(cmd, "b") == 0) {
        // anything else, or b: brake right now
        motors_stop();
        snprintf(reply, sizeof(reply), "stopped");
    } else if (cmd[0] == 'x') {
        motors_stop();
        motors_enable(false);
        snprintf(reply, sizeof(reply), "motors off");
    } else {
        snprintf(reply, sizeof(reply), "unknown command: %.100s", cmd);
    }
    comms_send(reply);
}

// timer interrupt every 1 ms that wakes up motor_task
static bool IRAM_ATTR motor_timer_isr(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *ctx)
{
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(motor_task_handle, &woken); // wake up motor task
    return woken == pdTRUE;
}

static void motor_timer_start(void)
{

    // setting up the timer
    gptimer_handle_t timer;
    gptimer_config_t cfg = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&cfg, &timer));

    // attatching the function to the interrupt
    gptimer_event_callbacks_t cbs = {.on_alarm = motor_timer_isr};
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(timer, &cbs, NULL));

    gptimer_alarm_config_t alarm = {
        .alarm_count = 1000000 / MOTOR_HZ,
        .reload_count = 0,
        .flags.auto_reload_on_alarm = true,
    };
    // enable the timer
    ESP_ERROR_CHECK(gptimer_set_alarm_action(timer, &alarm));
    ESP_ERROR_CHECK(gptimer_enable(timer));
    ESP_ERROR_CHECK(gptimer_start(timer));
}

// prints and/or sends the encoder counts ENC_REPORT_HZ times a second while were testing them
// its own low priority task on core 0 so printing never slows down motor_task
static void enc_report_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
    char msg[MSG_LEN];
    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1000 / ENC_REPORT_HZ));
        snprintf(msg, sizeof(msg), "enc L: %ld  R: %ld", (long)encoder_count(ENC_LEFT), (long)encoder_count(ENC_RIGHT));
        if (PRINT_ENC) {
            printf("%s\n", msg);
        }
        if (SEND_ENC) {
            comms_send(msg);   // dropped if were not connected
        }
    }
}

static void motor_task(void *arg)
{
    // set up the encoders and timer here so their interrupts run on core 1 not the wifi core
    motor_pins_start();
    encoder_start();
    if (PRINT_ENC || SEND_ENC) {
        xTaskCreatePinnedToCore(enc_report_task, "enc_report", STACK_STATS, NULL, PRIO_STATS, NULL, COMMS_CORE);
    }
    motor_timer_start();
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    char cmd[MSG_LEN];

    while (1) {
        // sleep until the timer wakes us up (from the ISR)
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        esp_task_wdt_reset();
        int64_t loop_start = esp_timer_get_time();
        motor_ticks++;

        speed_measure();   // update each wheel's measured speed every tick, the PI needs it fresh
        tof_have = tof_latest(&tof_now);

        // receive takes it out of the mailbox so we never run the same command twice
        if (xQueueReceive(cmd_mailbox, cmd, 0) == pdTRUE) {
            // TODO: switch to whatever the ai sends once we know
            handle_command(cmd);
        }

        // before the drive code, so if it brakes nothing below turns the motors back on this tick
        guard_check(&tof_now, tof_have);

        if (step.active) {
            step_update();
        } else if (turn.active) {
            turn_update();   // checks the counts every tick so it brakes within 1 ms of the target
            if (speed_ctl.active && control_due()) {
                speed_update();
            }
        } else if (speed_ctl.active && control_due()) {
            speed_update();
        }

        int64_t loop_us = esp_timer_get_time() - loop_start;
        if (loop_us > loop_us_max) {
            loop_us_max = loop_us;
        }
    }
}

void motor_start(void)
{
    cmd_mailbox = xQueueCreate(1, MSG_LEN);
    xTaskCreatePinnedToCore(motor_task, "motor", STACK_MOTOR, NULL, PRIO_MOTOR, &motor_task_handle, RT_CORE);
}

void motor_command(const char *text)
{
    char buf[MSG_LEN];
    strlcpy(buf, text, sizeof(buf));
    xQueueOverwrite(cmd_mailbox, buf);
}
