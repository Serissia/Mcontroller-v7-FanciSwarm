#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float z, vx, vy, vz;                // cm, cm/s (world frame, z up)
    float yaw, yaw_rate, pitch, roll;   // rad, rad/s, rad, rad
} DeckFlightState;

typedef struct {
    uint16_t magic_ver;
    uint16_t commit_count;
    float online_z_rad_s;
    float res_z_rad_s;
    float baro_z_cm;
    int16_t temp_raw;
    uint16_t max_still_ms;
    uint16_t mag_age_ms;
    uint16_t baro_age_ms;
    uint16_t rej_stale;
    uint16_t rej_height_vel;
    uint16_t rej_acc_gyro;
    uint16_t rej_mag;
    uint8_t state;
    uint8_t reason;
    uint8_t flags;
} DeckGyroBiasDiag;

bool deck_read_flight_state(DeckFlightState *state);
bool deck_read_gyro_bias_diag(DeckGyroBiasDiag *diag);
void deck_transmit_flight_state(void);

#ifdef __cplusplus
}
#endif
