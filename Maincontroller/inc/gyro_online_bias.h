#pragma once

#include <cmath>
#include <cstdint>

struct GyroOnlineBiasInput {
    uint32_t now_ms;
    bool preflight_stopped;
    bool has_nav_state;
    bool has_mag;
    bool has_rangefinder;
    uint32_t ahrs_age_ms;
    uint32_t baro_age_ms;
    uint32_t mag_age_ms;
    float pos_z_cm;
    float rangefinder_alt_cm;
    float vel_x_cm_s;
    float vel_y_cm_s;
    float vel_z_cm_s;
    float accel_corr_x;
    float accel_corr_y;
    float accel_corr_z;
    float accel_filt_x;
    float accel_filt_y;
    float accel_filt_z;
    float gyro_raw_x;
    float gyro_raw_y;
    float gyro_raw_z;
    float boot_offset_x;
    float boot_offset_y;
    float boot_offset_z;
    float mag_filt_x;
    float mag_filt_y;
    float mag_filt_z;
};

enum GyroOnlineBiasState : uint8_t {
    GYRO_ONLINE_BIAS_DISABLED = 0,
    GYRO_ONLINE_BIAS_NOT_STILL = 1,
    GYRO_ONLINE_BIAS_DWELLING = 2,
    GYRO_ONLINE_BIAS_TRACKING = 3
};

enum GyroOnlineBiasReason : uint8_t {
    GYRO_BIAS_RSN_TRACKING = 0,
    GYRO_BIAS_RSN_DISARM_GATE = 1,
    GYRO_BIAS_RSN_STALE_OR_INVALID = 2,
    GYRO_BIAS_RSN_HEIGHT_OR_VEL = 3,
    GYRO_BIAS_RSN_ACCEL_OR_GYRO = 4,
    GYRO_BIAS_RSN_MAG_DRIFT_OR_RATE = 5,
    GYRO_BIAS_RSN_DWELL_OR_VERIFY = 6
};

struct GyroOnlineBiasStats {
    uint16_t commit_count;
    uint16_t max_still_ms;
    uint16_t rej_stale;
    uint16_t rej_height_vel;
    uint16_t rej_acc_gyro;
    uint16_t rej_mag;
};

/**
 * @brief Preflight-only, body-Z-only online gyro bias tracker.
 *
 * Owned exclusively by the IMU sampling task after boot calibration completes.
 * Enforces sensor freshness timestamps, real barometric height stability
 * (plus optional rangefinder ground check), 0.5 s block spread gates, a 2.0 s
 * stillness dwell, and a 4.0 s block-averaged horizontal magnetometer heading-rate
 * verification window before every bias commit (protecting real turns >= 0.005 rad/s).
 */
class GyroOnlineBiasTracker {
public:
    static constexpr float kGravityMss = 9.80665f;
    static constexpr float kGravityTolMss = 0.50f;
    static constexpr float kAccelRefTolMss = 0.15f;
    static constexpr float kAccelBlockSpreadMaxMss = 0.60f;
    static constexpr float kGyroCorrNormMaxRadS = 0.04f;
    static constexpr float kGyroBlockSpreadMaxRadS = 0.05f;
    static constexpr float kBaroRelZMaxCm = 40.0f;
    static constexpr float kRangefinderMaxCm = 25.0f;
    static constexpr float kVelMaxCmS = 5.0f;
    static constexpr float kMagMinNorm = 1.0e-3f;
    static constexpr float kMagInstantDriftMax = 0.045f;
    static constexpr float kMagRateMaxRadS = 0.0030f;
    static constexpr float kMagWindowDeltaMaxRad = 0.015f;

    static constexpr uint32_t kMaxPreemptSkewMs = 2u;
    static constexpr uint32_t kMaxAhrsAgeMs = 150u;
    static constexpr uint32_t kMaxBaroAgeMs = 500u;
    static constexpr uint32_t kMaxMagAgeMs = 250u;
    static constexpr uint32_t kMaxSampleGapMs = 50u;
    static constexpr uint32_t kBlockDurationMs = 500u;
    static constexpr uint32_t kMinBlockSamples = 50u;
    static constexpr uint32_t kDwellRequiredMs = 2000u;
    static constexpr uint32_t kCandidateVerifyMs = 4000u;

    static constexpr float kTimeConstantS = 15.0f;
    static constexpr float kMaxStepPerCommitRadS = 0.0030f;
    static constexpr float kWorkingLimitRadS = 0.025f;
    static constexpr float kCandBlockMeanSpreadMaxRadS = 0.0022f;

    /** Only tolerates <= 2 ms preemption skew; larger future/stale deltas return UINT32_MAX. */
    static uint32_t safeAgeMs(uint32_t now_ms, uint32_t sample_ms) {
        const uint32_t diff = now_ms - sample_ms;
        if (diff <= (UINT32_MAX / 2u)) {
            return diff;
        }
        const uint32_t ahead = sample_ms - now_ms;
        return (ahead <= kMaxPreemptSkewMs) ? 0u : UINT32_MAX;
    }

    void resetAll() {
        bias_z_ = 0.0f;
        saturated_ = false;
        stats_ = GyroOnlineBiasStats{};
        resetStillness(GYRO_ONLINE_BIAS_DISABLED, GYRO_BIAS_RSN_DISARM_GATE, false);
    }

    void onInvalidSample() {
        resetStillness(GYRO_ONLINE_BIAS_NOT_STILL, GYRO_BIAS_RSN_STALE_OR_INVALID, true);
    }

    void step(const GyroOnlineBiasInput &in) {
        if (!in.preflight_stopped) {
            resetStillness(GYRO_ONLINE_BIAS_DISABLED, GYRO_BIAS_RSN_DISARM_GATE, false);
            return;
        }
        if (!in.has_nav_state || !in.has_mag ||
            in.ahrs_age_ms > kMaxAhrsAgeMs ||
            in.baro_age_ms > kMaxBaroAgeMs ||
            in.mag_age_ms > kMaxMagAgeMs ||
            !inputsFinite(in)) {
            resetStillness(GYRO_ONLINE_BIAS_NOT_STILL, GYRO_BIAS_RSN_STALE_OR_INVALID, true);
            return;
        }

        if (has_last_sample_ms_) {
            if (in.now_ms == last_sample_ms_) {
                return; /* Skip duplicate tick without double-counting. */
            }
            const uint32_t dt_ms = in.now_ms - last_sample_ms_;
            if (dt_ms > (UINT32_MAX / 2u)) {
                /* True backward tick: clear window so now_ms - block_start_ms_ never underflows. */
                resetStillness(GYRO_ONLINE_BIAS_NOT_STILL, GYRO_BIAS_RSN_STALE_OR_INVALID, true);
                last_sample_ms_ = in.now_ms;
                has_last_sample_ms_ = true;
                return;
            }
            if (dt_ms > kMaxSampleGapMs) {
                resetStillness(GYRO_ONLINE_BIAS_NOT_STILL, GYRO_BIAS_RSN_STALE_OR_INVALID, true);
                last_sample_ms_ = in.now_ms;
                has_last_sample_ms_ = true;
                return;
            }
        }
        last_sample_ms_ = in.now_ms;
        has_last_sample_ms_ = true;

        if ((in.has_rangefinder && (in.rangefinder_alt_cm < -5.0f || in.rangefinder_alt_cm >= kRangefinderMaxCm)) ||
            std::fabs(in.vel_x_cm_s) >= kVelMaxCmS ||
            std::fabs(in.vel_y_cm_s) >= kVelMaxCmS ||
            std::fabs(in.vel_z_cm_s) >= kVelMaxCmS) {
            resetStillness(GYRO_ONLINE_BIAS_NOT_STILL, GYRO_BIAS_RSN_HEIGHT_OR_VEL, true);
            return;
        }

        const float acc_norm = norm3(in.accel_corr_x, in.accel_corr_y, in.accel_corr_z);
        if (std::fabs(acc_norm - kGravityMss) >= kGravityTolMss) {
            resetStillness(GYRO_ONLINE_BIAS_NOT_STILL, GYRO_BIAS_RSN_ACCEL_OR_GYRO, true);
            return;
        }

        const float corr_gx = in.gyro_raw_x - in.boot_offset_x;
        const float corr_gy = in.gyro_raw_y - in.boot_offset_y;
        const float raw_z_res = in.gyro_raw_z - in.boot_offset_z;
        const float corr_gz = raw_z_res - bias_z_;
        if (norm3(corr_gx, corr_gy, corr_gz) >= kGyroCorrNormMaxRadS) {
            resetStillness(GYRO_ONLINE_BIAS_NOT_STILL, GYRO_BIAS_RSN_ACCEL_OR_GYRO, true);
            return;
        }

        const float mag_h_norm = std::hypot(in.mag_filt_x, in.mag_filt_y);
        if (mag_h_norm < kMagMinNorm) {
            resetStillness(GYRO_ONLINE_BIAS_NOT_STILL, GYRO_BIAS_RSN_STALE_OR_INVALID, true);
            return;
        }
        const float mag_ux = in.mag_filt_x / mag_h_norm;
        const float mag_uy = in.mag_filt_y / mag_h_norm;

        if (!dwell_ref_valid_) {
            dwell_accel_ref_[0] = in.accel_filt_x;
            dwell_accel_ref_[1] = in.accel_filt_y;
            dwell_accel_ref_[2] = in.accel_filt_z;
            dwell_mag_ref_[0] = mag_ux;
            dwell_mag_ref_[1] = mag_uy;
            dwell_z_ref_cm_ = in.pos_z_cm;
            dwell_ref_valid_ = true;
        } else {
            if (std::fabs(in.pos_z_cm - dwell_z_ref_cm_) >= kBaroRelZMaxCm) {
                resetStillness(GYRO_ONLINE_BIAS_NOT_STILL, GYRO_BIAS_RSN_HEIGHT_OR_VEL, true);
                return;
            }
            const float acc_ref_diff = norm3(in.accel_filt_x - dwell_accel_ref_[0],
                                             in.accel_filt_y - dwell_accel_ref_[1],
                                             in.accel_filt_z - dwell_accel_ref_[2]);
            if (acc_ref_diff >= kAccelRefTolMss) {
                resetStillness(GYRO_ONLINE_BIAS_NOT_STILL, GYRO_BIAS_RSN_ACCEL_OR_GYRO, true);
                return;
            }
            const float mag_unit_diff = std::hypot(mag_ux - dwell_mag_ref_[0],
                                                   mag_uy - dwell_mag_ref_[1]);
            if (mag_unit_diff >= kMagInstantDriftMax) {
                resetStillness(GYRO_ONLINE_BIAS_NOT_STILL, GYRO_BIAS_RSN_MAG_DRIFT_OR_RATE, true);
                return;
            }
        }

        if (!block_active_) {
            startBlock(in, raw_z_res, mag_ux, mag_uy);
        } else {
            updateMinMax(acc_min_, acc_max_, in.accel_corr_x, in.accel_corr_y, in.accel_corr_z);
            updateMinMax(gyro_min_, gyro_max_, in.gyro_raw_x, in.gyro_raw_y, in.gyro_raw_z);
            if (!spreadWithin(acc_min_, acc_max_, kAccelBlockSpreadMaxMss) ||
                !spreadWithin(gyro_min_, gyro_max_, kGyroBlockSpreadMaxRadS)) {
                resetStillness(GYRO_ONLINE_BIAS_NOT_STILL, GYRO_BIAS_RSN_ACCEL_OR_GYRO, true);
                return;
            }
            block_gz_res_sum_ += static_cast<double>(raw_z_res);
            block_mag_ux_sum_ += static_cast<double>(mag_ux);
            block_mag_uy_sum_ += static_cast<double>(mag_uy);
            block_samples_++;
        }

        const uint32_t block_elapsed_ms = in.now_ms - block_start_ms_;
        if (block_elapsed_ms >= kBlockDurationMs) {
            if (block_samples_ < kMinBlockSamples) {
                resetStillness(GYRO_ONLINE_BIAS_NOT_STILL, GYRO_BIAS_RSN_STALE_OR_INVALID, true);
                return;
            }

            const float block_mag_x = static_cast<float>(block_mag_ux_sum_ / static_cast<double>(block_samples_));
            const float block_mag_y = static_cast<float>(block_mag_uy_sum_ / static_cast<double>(block_samples_));
            const float block_mag_n = std::hypot(block_mag_x, block_mag_y);
            if (block_mag_n < 0.5f) {
                resetStillness(GYRO_ONLINE_BIAS_NOT_STILL, GYRO_BIAS_RSN_MAG_DRIFT_OR_RATE, true);
                return;
            }
            const float block_mag_ux = block_mag_x / block_mag_n;
            const float block_mag_uy = block_mag_y / block_mag_n;
            const uint32_t block_center_ms = block_start_ms_ + (block_elapsed_ms / 2u);

            if (clean_still_ms_ >= kDwellRequiredMs) {
                const float block_mean_z_res =
                    static_cast<float>(block_gz_res_sum_ / static_cast<double>(block_samples_));
                if (!cand_active_) {
                    cand_active_ = true;
                    cand_start_ms_ = block_start_ms_;
                    cand_first_center_ms_ = block_center_ms;
                    cand_mag_start_[0] = block_mag_ux;
                    cand_mag_start_[1] = block_mag_uy;
                    cand_gz_res_sum_ = 0.0;
                    cand_samples_ = 0u;
                    cand_block_mean_min_ = block_mean_z_res;
                    cand_block_mean_max_ = block_mean_z_res;
                } else {
                    if (block_mean_z_res < cand_block_mean_min_) cand_block_mean_min_ = block_mean_z_res;
                    if (block_mean_z_res > cand_block_mean_max_) cand_block_mean_max_ = block_mean_z_res;
                    if ((cand_block_mean_max_ - cand_block_mean_min_) >= kCandBlockMeanSpreadMaxRadS) {
                        resetStillness(GYRO_ONLINE_BIAS_NOT_STILL, GYRO_BIAS_RSN_ACCEL_OR_GYRO, true);
                        return;
                    }
                }
                cand_gz_res_sum_ += block_gz_res_sum_;
                cand_samples_ += block_samples_;

                const uint32_t cand_elapsed_ms = in.now_ms - cand_start_ms_;
                const float cand_mag_delta = headingDeltaRad(cand_mag_start_[0], cand_mag_start_[1],
                                                             block_mag_ux, block_mag_uy);
                if (cand_mag_delta >= kMagWindowDeltaMaxRad) {
                    resetStillness(GYRO_ONLINE_BIAS_NOT_STILL, GYRO_BIAS_RSN_MAG_DRIFT_OR_RATE, true);
                    return;
                }

                if (cand_elapsed_ms >= kCandidateVerifyMs) {
                    const uint32_t center_span_ms = block_center_ms - cand_first_center_ms_;
                    const float center_dt_s = static_cast<float>(center_span_ms) * 0.001f;
                    if (center_dt_s <= 1.0f || (cand_mag_delta / center_dt_s) > kMagRateMaxRadS) {
                        resetStillness(GYRO_ONLINE_BIAS_NOT_STILL, GYRO_BIAS_RSN_MAG_DRIFT_OR_RATE, true);
                        return;
                    }

                    const float dt_s = static_cast<float>(cand_elapsed_ms) * 0.001f;
                    const float cand_mean_z_res =
                        static_cast<float>(cand_gz_res_sum_ / static_cast<double>(cand_samples_));
                    const float alpha = 1.0f - std::exp(-dt_s / kTimeConstantS);
                    float step_z = alpha * (cand_mean_z_res - bias_z_);
                    if (step_z > kMaxStepPerCommitRadS) {
                        step_z = kMaxStepPerCommitRadS;
                    } else if (step_z < -kMaxStepPerCommitRadS) {
                        step_z = -kMaxStepPerCommitRadS;
                    }
                    float next_bias = bias_z_ + step_z;
                    if (next_bias > kWorkingLimitRadS) {
                        next_bias = kWorkingLimitRadS;
                        saturated_ = true;
                    } else if (next_bias < -kWorkingLimitRadS) {
                        next_bias = -kWorkingLimitRadS;
                        saturated_ = true;
                    } else {
                        saturated_ = false;
                    }
                    bias_z_ = next_bias;
                    if (stats_.commit_count < UINT16_MAX) {
                        stats_.commit_count++;
                    }
                    state_ = GYRO_ONLINE_BIAS_TRACKING;
                    reason_ = GYRO_BIAS_RSN_TRACKING;
                    cand_active_ = false;
                } else if (state_ != GYRO_ONLINE_BIAS_TRACKING) {
                    state_ = GYRO_ONLINE_BIAS_DWELLING;
                    reason_ = GYRO_BIAS_RSN_DWELL_OR_VERIFY;
                }
            } else {
                state_ = GYRO_ONLINE_BIAS_DWELLING;
                reason_ = GYRO_BIAS_RSN_DWELL_OR_VERIFY;
            }

            if (clean_still_ms_ <= UINT32_MAX - block_elapsed_ms) {
                clean_still_ms_ += block_elapsed_ms;
            } else {
                clean_still_ms_ = UINT32_MAX;
            }
            const uint16_t clamped_still = (clean_still_ms_ > UINT16_MAX)
                ? UINT16_MAX : static_cast<uint16_t>(clean_still_ms_);
            if (clamped_still > stats_.max_still_ms) {
                stats_.max_still_ms = clamped_still;
            }

            block_active_ = false;
        } else if (state_ != GYRO_ONLINE_BIAS_TRACKING) {
            state_ = GYRO_ONLINE_BIAS_DWELLING;
            reason_ = GYRO_BIAS_RSN_DWELL_OR_VERIFY;
        }
    }

    float biasZ() const { return bias_z_; }
    bool saturated() const { return saturated_; }
    GyroOnlineBiasState state() const { return state_; }
    GyroOnlineBiasReason reason() const { return reason_; }
    uint32_t cleanStillMs() const { return clean_still_ms_; }
    const GyroOnlineBiasStats &stats() const { return stats_; }

private:
    static float norm3(float x, float y, float z) {
        return std::sqrt(x * x + y * y + z * z);
    }

    static float headingDeltaRad(float ux0, float uy0, float ux1, float uy1) {
        const float cross = ux0 * uy1 - uy0 * ux1;
        const float dot = ux0 * ux1 + uy0 * uy1;
        return std::fabs(std::atan2(cross, dot));
    }

    static bool inputsFinite(const GyroOnlineBiasInput &in) {
        const float vals[] = {
            in.pos_z_cm, in.rangefinder_alt_cm,
            in.vel_x_cm_s, in.vel_y_cm_s, in.vel_z_cm_s,
            in.accel_corr_x, in.accel_corr_y, in.accel_corr_z,
            in.accel_filt_x, in.accel_filt_y, in.accel_filt_z,
            in.gyro_raw_x, in.gyro_raw_y, in.gyro_raw_z,
            in.boot_offset_x, in.boot_offset_y, in.boot_offset_z,
            in.mag_filt_x, in.mag_filt_y, in.mag_filt_z
        };
        for (float v : vals) {
            if (!std::isfinite(v)) {
                return false;
            }
        }
        return true;
    }

    static void updateMinMax(float mn[3], float mx[3], float x, float y, float z) {
        const float v[3] = {x, y, z};
        for (int i = 0; i < 3; ++i) {
            if (v[i] < mn[i]) mn[i] = v[i];
            if (v[i] > mx[i]) mx[i] = v[i];
        }
    }

    static bool spreadWithin(const float mn[3], const float mx[3], float max_spread) {
        for (int i = 0; i < 3; ++i) {
            if ((mx[i] - mn[i]) >= max_spread) {
                return false;
            }
        }
        return true;
    }

    static void incSat16(uint16_t &v) {
        if (v < UINT16_MAX) {
            v++;
        }
    }

    void startBlock(const GyroOnlineBiasInput &in, float raw_z_res, float mag_ux, float mag_uy) {
        block_active_ = true;
        block_start_ms_ = in.now_ms;
        block_samples_ = 1u;
        block_gz_res_sum_ = static_cast<double>(raw_z_res);
        block_mag_ux_sum_ = static_cast<double>(mag_ux);
        block_mag_uy_sum_ = static_cast<double>(mag_uy);
        acc_min_[0] = acc_max_[0] = in.accel_corr_x;
        acc_min_[1] = acc_max_[1] = in.accel_corr_y;
        acc_min_[2] = acc_max_[2] = in.accel_corr_z;
        gyro_min_[0] = gyro_max_[0] = in.gyro_raw_x;
        gyro_min_[1] = gyro_max_[1] = in.gyro_raw_y;
        gyro_min_[2] = gyro_max_[2] = in.gyro_raw_z;
    }

    void resetStillness(GyroOnlineBiasState new_state, GyroOnlineBiasReason new_reason, bool count_rej) {
        /* Count rejection on transition into a rejection reason or when interrupting an active dwell/block. */
        if (count_rej && (reason_ != new_reason || dwell_ref_valid_ || block_active_ || cand_active_)) {
            switch (new_reason) {
                case GYRO_BIAS_RSN_STALE_OR_INVALID: incSat16(stats_.rej_stale); break;
                case GYRO_BIAS_RSN_HEIGHT_OR_VEL:    incSat16(stats_.rej_height_vel); break;
                case GYRO_BIAS_RSN_ACCEL_OR_GYRO:    incSat16(stats_.rej_acc_gyro); break;
                case GYRO_BIAS_RSN_MAG_DRIFT_OR_RATE:incSat16(stats_.rej_mag); break;
                default: break;
            }
        }
        state_ = new_state;
        reason_ = new_reason;
        dwell_ref_valid_ = false;
        block_active_ = false;
        block_samples_ = 0u;
        block_gz_res_sum_ = 0.0;
        block_mag_ux_sum_ = 0.0;
        block_mag_uy_sum_ = 0.0;
        cand_active_ = false;
        cand_samples_ = 0u;
        cand_gz_res_sum_ = 0.0;
        clean_still_ms_ = 0u;
        has_last_sample_ms_ = false;
    }

    float bias_z_ = 0.0f;
    bool saturated_ = false;
    GyroOnlineBiasState state_ = GYRO_ONLINE_BIAS_DISABLED;
    GyroOnlineBiasReason reason_ = GYRO_BIAS_RSN_DISARM_GATE;
    GyroOnlineBiasStats stats_{};

    bool has_last_sample_ms_ = false;
    uint32_t last_sample_ms_ = 0u;

    bool dwell_ref_valid_ = false;
    float dwell_accel_ref_[3] = {0.0f, 0.0f, 0.0f};
    float dwell_mag_ref_[2] = {0.0f, 0.0f};
    float dwell_z_ref_cm_ = 0.0f;

    bool block_active_ = false;
    uint32_t block_start_ms_ = 0u;
    uint32_t block_samples_ = 0u;
    double block_gz_res_sum_ = 0.0;
    double block_mag_ux_sum_ = 0.0;
    double block_mag_uy_sum_ = 0.0;
    float acc_min_[3] = {0.0f, 0.0f, 0.0f};
    float acc_max_[3] = {0.0f, 0.0f, 0.0f};
    float gyro_min_[3] = {0.0f, 0.0f, 0.0f};
    float gyro_max_[3] = {0.0f, 0.0f, 0.0f};

    bool cand_active_ = false;
    uint32_t cand_start_ms_ = 0u;
    uint32_t cand_first_center_ms_ = 0u;
    uint32_t cand_samples_ = 0u;
    double cand_gz_res_sum_ = 0.0;
    float cand_mag_start_[2] = {0.0f, 0.0f};
    float cand_block_mean_min_ = 0.0f;
    float cand_block_mean_max_ = 0.0f;

    uint32_t clean_still_ms_ = 0u;
};
