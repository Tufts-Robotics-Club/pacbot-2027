#pragma once

// wifi name, password and the laptops ip live in secrets.h so they dont end up on github
// copy secrets.example.h to secrets.h and fill it in
#include "secrets.h"

#define SERVER_PORT      8765     // same port server.py listens on
#define WS_RECONNECT_MS  3000     // same 3 s retry as the club's arduino client

// wifi already runs on core 0 so our wifi stuff goes there too
// core 1 is only for the robot
#define COMMS_CORE    0
#define RT_CORE       1

// higher number wins (wifi is 23 on core 0)
#define PRIO_MOTOR    22
#define PRIO_IMU      21
#define PRIO_TOF      20
#define PRIO_REPLY    5
#define PRIO_IMU_SEND 4
#define PRIO_STATS    1

// stack sizes are in bytes on the esp32 not words
// sized off what stats_task measured plus room for the real sensor and motor code
#define STACK_MOTOR   4096   // sscanf/snprintf for the motor commands need more than 2048
#define STACK_TOF     3072
#define STACK_IMU     3072
#define STACK_REPLY   4096   // sends everything to the server. 2048 got down to 468 free once tof was added, and
                             // the websocket library's error logging can take a lot more than that
#define STACK_STATS   3072   // printing floats takes more stack
#define STACK_IMU_SEND 3072  // same reason

#define MOTOR_HZ      1000
#define TOF_HZ        100
#define IMU_HZ        200

// i2c bus for our sensors
#define I2C_SDA       21
#define I2C_SCL       22
#define I2C_HZ        400000   // fastest the imu can do over i2c

#define IMU_ADDR      0x69     // sparkfun qwiic icm-20948 (0x68 if the ADR jumper is closed)

#define PRINT_IMU     1        // prints imu readings 5 times a second, set to 0 once its working

#define SEND_IMU      1        // sends imu readings to the server
#define IMU_SEND_HZ   50       // same 50 Hz as the club's imu code

#define MSG_LEN       128      // longest message to or from the computer (imu json is ~70)

#define NUM_TOF       4        // one wall sensor per side

// VL53L4CD time of flight sensors (port of the pacbot-sensors TOF-Sensor code).
// index = the number on the tape - 1, and goes clockwise from the front like the NESW directions:
//   tape 1 = [0] front, tape 2 = [1] right, tape 3 = [2] back, tape 4 = [3] left
// XSHUT holds a sensor off when low. they all start at i2c address 0x29, so at boot they get turned on one at
// a time and each one moves to its own address (0x2A..0x2D, nowhere near the imu at 0x69)
#define TOF_XSHUT_PINS   {4, 13, 14, 15}
#define TOF_FIRST_ADDR   0x2A
// subtracted from each sensor's reading. from the breadboard tests against foam (tape 1..4), remeasure on the robot
#define TOF_OFFSETS_MM   {16, 16, 18, 20}
// lane centering (motor.c). LANE_MM is the official 7" passage. TOF_SIDE_SPAN_MM is how far apart the left and
// right sensors are (measured 137.24 on the unfinished chassis, 12/4). they only set the starting guess for how far
// each wall should read when centered: driving between two walls corrects it (see center_side_mm in motor.c)
#define LANE_MM            177.8f
#define TOF_SIDE_SPAN_MM   137.2f
// how long each measurement takes, 10..200 ms. longer = less noise but older readings. the breadboard used 200
// (5 a second), way too slow for driving: at 200 mm/s the robot moves 4 cm per reading. 20 ms = 50 a second
#define TOF_BUDGET_MS    20
#define TOF_STALE_MS     1000  // no new reading for this long = the sensor is lost
#define TOF_RETRY_MS     1000  // how often to try bringing a lost sensor back

#define SEND_TOF         1     // sends the readings to the server (shows up in console.py's panel)
#define TOF_REPORT_HZ    5

// motors on the L293D. left and right are swapped from the arduino encoder test
// EN is the master on/off (low = both outputs off, motor coasts)
// PWM goes on the A inputs (1A/2A for the left motor, 3A/4A for the right). forward = PWM on 2A/4A with
// 1A/3A low, backward = the other way, both low = brake
#define LEFT_EN       25   // L293D pin 1 (1,2EN), 12k pull down
#define LEFT_1A       26   // L293D pin 2 (1A)
#define LEFT_2A       27   // L293D pin 7 (2A)
#define RIGHT_EN      23   // L293D pin 9 (3,4EN), 12k pull down
#define RIGHT_3A      19   // L293D pin 10 (3A)
#define RIGHT_4A      18   // L293D pin 15 (4A)
#define MOTOR_PWM_HZ  300  // same as the arduino version, the L293D is slow so keep this low

// motor encoders, same pins as the arduino encoder test
#define LEFT_ENC_A    16
#define LEFT_ENC_B    17
#define RIGHT_ENC_A   32
#define RIGHT_ENC_B   33
#define LEFT_ENC_REVERSED  0   // set to 1 on a wheel whose count goes down when it turns forward
#define RIGHT_ENC_REVERSED 1

#define PRINT_ENC     0        // prints encoder counts to usb serial, set to 0 once its working
#define SEND_ENC      1        // sends encoder counts to the server (shows up in console.py as "robot: enc ...")
#define ENC_REPORT_HZ 5        // how often the counts get printed/sent

// robot geometry, prototype chassis. redo on the real chassis
// counts per wheel turn = 12 per motor turn x 75.81:1 gearbox (hand test gave 906-909)
#define COUNTS_PER_REV  909.7f
#define WHEEL_DIAM_MM   34.0f    // pololu spec (calipers read 33), fine tune later with a 1 m drive test
#define TRACK_WIDTH_MM  137.5f   // new chassis: ruler said 135, 3x tcw 360 came up ~20 deg short in total -> 135 x 1080/1060. check with the gyro once the imu works
#define MM_PER_COUNT    (3.14159265f * WHEEL_DIAM_MM / COUNTS_PER_REV)   // ~0.117 mm
#define CELL_MM         (3.5f * 25.4f)   // one maze grid cell is 3.5 in = 88.9 mm
