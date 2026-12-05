#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "config.h"

// index into the arrays below, clockwise from the front (same order as the tape numbers 1..4)
enum { TOF_FRONT, TOF_RIGHT, TOF_BACK, TOF_LEFT };

typedef enum {
    TOF_LOST,     // sensor isnt answering (unplugged, or it reset). it gets retried every TOF_RETRY_MS
    TOF_WAITING,  // sensor is set up, no reading yet
    TOF_OK,       // mm is a good distance (offset already taken off)
    TOF_FAR,      // nothing in range (~1.3 m max), mm means nothing
    TOF_BAD,      // the sensor said the reading isnt good (see status), mm means nothing
} tof_state_t;

typedef struct {
    uint16_t    mm[NUM_TOF];       // distance with the offset taken off, only means something when state is TOF_OK
    tof_state_t state[NUM_TOF];
    uint8_t     status[NUM_TOF];   // the sensor's own range status (0 = good), for debugging TOF_BAD
    int64_t     t_us;
} tof_data_t;

void tof_start(void);

// copies the newest reading into out. false if there isnt one yet
bool tof_latest(tof_data_t *out);
