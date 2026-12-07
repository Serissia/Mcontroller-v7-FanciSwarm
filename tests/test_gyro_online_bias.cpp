#include "gyro_online_bias.h"

#include <cassert>
#include <cmath>
#include <cstdio>

static GyroOnlineBiasInput makeStillInput(uint32_t now_ms, float true_drift_z) {
    GyroOnlineBiasInput in{};
    in.now_ms = now_ms;
    in.preflight_stopped = true;
    in.has_nav_state = true;
    in.has_mag = true;
    in.has_rangefinder = false;
    in.ahrs_age_ms = 2u;
    in.baro_age_ms = 20u;
    in.mag_age_ms = 10u;
    in.pos_z_cm = -55.0f; /* Negative baro drift on ground must NOT block tracking! */
    in.rangefinder_alt_cm = 0.0f;
    in.vel_x_cm_s = 0.0f;
    in.vel_y_cm_s = 0.0f;
    in.vel_z_cm_s = 0.0f;
    in.accel_corr_x = 0.05f;
    in.accel_corr_y = -0.04f;
    in.accel_corr_z = -9.80665f;
    in.accel_filt_x = 0.05f;
    in.accel_filt_y = -0.04f;
    in.accel_filt_z = -9.80665f;
    in.boot_offset_x = 0.01f;
    in.boot_offset_y = -0.02f;
    in.boot_offset_z = 0.03f;
    in.gyro_raw_x = in.boot_offset_x;
    in.gyro_raw_y = in.boot_offset_y;
    in.gyro_raw_z = in.boot_offset_z + true_drift_z;
    in.mag_filt_x = 0.30f;
    in.mag_filt_y = 0.10f;
    in.mag_filt_z = 0.40f;
    return in;
}

static void testSafeAgePreemptionSkew() {
    assert(GyroOnlineBiasTracker::safeAgeMs(10000u, 10001u) == 0u);
    assert(GyroOnlineBiasTracker::safeAgeMs(10000u, 10002u) == 0u);
    /* Large future skew (> 2 ms ahead) must be treated as stale UINT32_MAX, NOT 0! */
    assert(GyroOnlineBiasTracker::safeAgeMs(10000u, 10050u) == UINT32_MAX);
    assert(GyroOnlineBiasTracker::safeAgeMs(10000u, 9995u) == 5u);
    assert(GyroOnlineBiasTracker::safeAgeMs(5u, 0xFFFFFFFCu) == 9u);
}

static void testThermalRampWithRealisticSensorNoiseAndNegBaro() {
    GyroOnlineBiasTracker tracker;
    uint32_t t_ms = 1000u;

    /* 120 s thermal ramp from 0 to +0.012 rad/s with realistic indoor QMC5883 jitter (+/-1.0 deg)
     * and ICM-20608 raw gyro/accel noise while baro sits at -55 cm and slowly drifts to -85 cm. */
    for (int i = 0; i < 60000; ++i) {
        t_ms += 2u;
        const float elapsed_s = static_cast<float>(i) * 0.002f;
        const float drift_z = 0.012f * (elapsed_s / 120.0f);
        GyroOnlineBiasInput in = makeStillInput(t_ms, drift_z);
        in.pos_z_cm = -55.0f - 0.25f * elapsed_s;
        /* Deterministic zero-mean high-freq sensor noise */
        const float gyro_noise = 0.003f * std::sin(static_cast<float>(i) * 0.37f);
        const float acc_noise = 0.12f * std::sin(static_cast<float>(i) * 0.53f);
        const float mag_jitter = 0.016f * std::sin(static_cast<float>(i) * 0.19f); /* ~0.9 deg ptp */
        in.gyro_raw_z += gyro_noise;
        in.accel_corr_z += acc_noise;
        const float mx0 = 0.30f, my0 = 0.10f;
        in.mag_filt_x = mx0 * std::cos(mag_jitter) + my0 * std::sin(mag_jitter);
        in.mag_filt_y = -mx0 * std::sin(mag_jitter) + my0 * std::cos(mag_jitter);
        tracker.step(in);
        if (elapsed_s < 5.8f) {
            assert(tracker.biasZ() == 0.0f);
        }
    }
    assert(tracker.state() == GYRO_ONLINE_BIAS_TRACKING);
    assert(tracker.reason() == GYRO_BIAS_RSN_TRACKING);
    assert(!tracker.saturated());
    assert(tracker.stats().commit_count >= 25u);
    assert(tracker.stats().max_still_ms == UINT16_MAX);
    const float residual = 0.012f - tracker.biasZ();
    assert(residual > 0.0f && residual < 0.0025f);

    /* Hold steady for 40 s: converges within 0.0004 rad/s. */
    for (int i = 0; i < 20000; ++i) {
        t_ms += 2u;
        tracker.step(makeStillInput(t_ms, 0.012f));
    }
    assert(std::fabs(0.012f - tracker.biasZ()) < 0.0004f);

    tracker.resetAll();
    assert(tracker.biasZ() == 0.0f && tracker.cleanStillMs() == 0u);
}

static void testSlowHorizontalTurntablesRejected() {
    const float omegas[] = {0.010f, 0.005f, -0.005f};
    for (float omega : omegas) {
        GyroOnlineBiasTracker tracker;
        uint32_t t_ms = 5000u;
        for (int i = 0; i < 30000; ++i) { /* 60 seconds */
            t_ms += 2u;
            const float theta = omega * static_cast<float>(i) * 0.002f;
            GyroOnlineBiasInput in = makeStillInput(t_ms, omega);
            const float mx0 = 0.30f, my0 = 0.10f;
            in.mag_filt_x = mx0 * std::cos(theta) + my0 * std::sin(theta);
            in.mag_filt_y = -mx0 * std::sin(theta) + my0 * std::cos(theta);
            tracker.step(in);
        }
        assert(std::fabs(tracker.biasZ()) < 1e-6f);
    }
}

static void testMidTrackingSlowTurnRejected() {
    GyroOnlineBiasTracker tracker;
    uint32_t t_ms = 10000u;

    for (int i = 0; i < 25000; ++i) { /* 50 s */
        t_ms += 2u;
        tracker.step(makeStillInput(t_ms, 0.008f));
    }
    assert(tracker.state() == GYRO_ONLINE_BIAS_TRACKING);
    const float pre_turn_bias = tracker.biasZ();
    assert(std::fabs(pre_turn_bias - 0.008f) < 0.001f);

    const float omega = 0.005f;
    float bias_after_30s = 0.0f;
    for (int i = 0; i < 30000; ++i) { /* 60 s continuous turn */
        t_ms += 2u;
        const float theta = omega * static_cast<float>(i) * 0.002f;
        GyroOnlineBiasInput in = makeStillInput(t_ms, 0.008f + omega);
        const float mx0 = 0.30f, my0 = 0.10f;
        in.mag_filt_x = mx0 * std::cos(theta) + my0 * std::sin(theta);
        in.mag_filt_y = -mx0 * std::sin(theta) + my0 * std::cos(theta);
        tracker.step(in);
        if (i == 14999) {
            bias_after_30s = tracker.biasZ();
        }
    }
    assert(std::fabs(tracker.biasZ() - pre_turn_bias) < 2.0e-4f);
    assert(tracker.biasZ() == bias_after_30s);
}

static void testDisarmedPickupFreshnessAndArmFreeze() {
    GyroOnlineBiasTracker tracker;
    uint32_t t_ms = 10000u;

    for (int i = 0; i < 25000; ++i) {
        t_ms += 2u;
        tracker.step(makeStillInput(t_ms, 0.008f));
    }
    const float learned = tracker.biasZ();
    assert(tracker.state() == GYRO_ONLINE_BIAS_TRACKING);

    /* Stale magnetometer (> 250 ms) resets stillness and preserves learned bias. */
    t_ms += 2u;
    GyroOnlineBiasInput stale_mag = makeStillInput(t_ms, 0.015f);
    stale_mag.mag_age_ms = 300u;
    tracker.step(stale_mag);
    assert(tracker.state() == GYRO_ONLINE_BIAS_NOT_STILL);
    assert(tracker.reason() == GYRO_BIAS_RSN_STALE_OR_INVALID);
    assert(tracker.cleanStillMs() == 0u && tracker.biasZ() == learned);

    /* Lifting by +45 cm relative to dwell baro Z resets stillness and increments rej_height_vel. */
    for (int i = 0; i < 500; ++i) {
        t_ms += 2u;
        tracker.step(makeStillInput(t_ms, 0.008f));
    }
    const uint16_t rej_h_before = tracker.stats().rej_height_vel;
    t_ms += 2u;
    GyroOnlineBiasInput lifted_z = makeStillInput(t_ms, 0.008f);
    lifted_z.pos_z_cm = -10.0f; /* +45 cm above -55 cm dwell reference */
    tracker.step(lifted_z);
    assert(tracker.state() == GYRO_ONLINE_BIAS_NOT_STILL);
    assert(tracker.reason() == GYRO_BIAS_RSN_HEIGHT_OR_VEL);
    assert(tracker.stats().rej_height_vel == rej_h_before + 1u);
    assert(tracker.biasZ() == learned);

    /* Rangefinder alt >= 25 cm freezes learning. */
    t_ms += 2u;
    GyroOnlineBiasInput rf_high = makeStillInput(t_ms, 0.008f);
    rf_high.has_rangefinder = true;
    rf_high.rangefinder_alt_cm = 40.0f;
    tracker.step(rf_high);
    assert(tracker.state() == GYRO_ONLINE_BIAS_NOT_STILL);
    assert(tracker.reason() == GYRO_BIAS_RSN_HEIGHT_OR_VEL);

    /* Arming disables learning and preserves learned bias. */
    for (int i = 0; i < 2000; ++i) {
        t_ms += 2u;
        GyroOnlineBiasInput in = makeStillInput(t_ms, 0.015f);
        in.preflight_stopped = false;
        tracker.step(in);
    }
    assert(tracker.state() == GYRO_ONLINE_BIAS_DISABLED);
    assert(tracker.biasZ() == learned);
}

static void testDirectGapFromTrackingWraparoundAndClamp() {
    GyroOnlineBiasTracker tracker;
    uint32_t t_ms = 0xFFFFD000u;
    for (int i = 0; i < 15000; ++i) {
        t_ms += 2u;
        tracker.step(makeStillInput(t_ms, -0.006f));
    }
    assert(tracker.state() == GYRO_ONLINE_BIAS_TRACKING);
    const float after_wrap = tracker.biasZ();
    assert(after_wrap < -0.003f && after_wrap > -0.007f);

    /* Duplicate tick is skipped cleanly without resetting tracking. */
    const uint32_t still_before_dup = tracker.cleanStillMs();
    tracker.step(makeStillInput(t_ms, -0.006f));
    assert(tracker.state() == GYRO_ONLINE_BIAS_TRACKING && tracker.cleanStillMs() == still_before_dup);

    /* True backward tick resets stillness cleanly. */
    tracker.step(makeStillInput(t_ms - 10u, -0.006f));
    assert(tracker.state() == GYRO_ONLINE_BIAS_NOT_STILL && tracker.cleanStillMs() == 0u);

    /* Re-enter tracking, then test direct > 50 ms gap jump straight from active TRACKING. */
    t_ms += 10u;
    for (int i = 0; i < 5000; ++i) {
        t_ms += 2u;
        tracker.step(makeStillInput(t_ms, -0.006f));
    }
    assert(tracker.state() == GYRO_ONLINE_BIAS_TRACKING);
    t_ms += 200u;
    tracker.step(makeStillInput(t_ms, -0.006f));
    assert(tracker.state() == GYRO_ONLINE_BIAS_NOT_STILL);
    assert(tracker.reason() == GYRO_BIAS_RSN_STALE_OR_INVALID);
    assert(tracker.cleanStillMs() == 0u);

    for (int i = 0; i < 5000; ++i) {
        t_ms += 2u;
        tracker.step(makeStillInput(t_ms, -0.006f));
    }
    assert(tracker.state() == GYRO_ONLINE_BIAS_TRACKING);

    const float before_invalid = tracker.biasZ();
    tracker.onInvalidSample();
    assert(tracker.cleanStillMs() == 0u && tracker.biasZ() == before_invalid);

    /* Saturation clamp at ±0.025 rad/s. */
    tracker.resetAll();
    t_ms = 1000u;
    for (int i = 0; i < 50000; ++i) {
        t_ms += 2u;
        tracker.step(makeStillInput(t_ms, 0.030f));
    }
    assert(tracker.saturated());
    assert(std::fabs(tracker.biasZ() - GyroOnlineBiasTracker::kWorkingLimitRadS) < 1e-6f);
}

int main() {
    testSafeAgePreemptionSkew();
    testThermalRampWithRealisticSensorNoiseAndNegBaro();
    testSlowHorizontalTurntablesRejected();
    testMidTrackingSlowTurnRejected();
    testDisarmedPickupFreshnessAndArmFreeze();
    testDirectGapFromTrackingWraparoundAndClamp();
    std::puts("Fanci P1-1A online Z-axis gyro bias tracker tests passed");
    return 0;
}
