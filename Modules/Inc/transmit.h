#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float z, vx, vy, vz;                // cm, cm/s (world frame, z up)
    float yaw, yaw_rate, pitch, roll;   // rad, rad/s, rad, rad
} DeckFlightState;

bool deck_read_flight_state(DeckFlightState *state);
void deck_transmit_flight_state(void);

#ifdef __cplusplus
}
#endif
