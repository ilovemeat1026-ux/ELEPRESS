#pragma once
#include <cmath>

namespace acquire_guard {
enum class Decision { Continue, Hold, Abort };
// Same leg-joint limit as standing acquisition. Small balance corrections
// do not imply base travel. Keep the independent body-rotation guard.
inline bool stationary(double leg_speed, double gyro_speed) {
    return std::isfinite(leg_speed) && std::isfinite(gyro_speed)
        && leg_speed >= 0.0 && gyro_speed >= 0.0
        && leg_speed < 0.18 && gyro_speed < 0.15;
}

// r3y: identical logic to acquire_settle.hpp, but the thresholds are now fields so the
// arm-TAKEOVER (acquire) phase can be more patient (pause-and-resume on a leg rebalance)
// while the near-wall reach/press phases keep the original strict 0.25 abort. Defaults
// reproduce the original guard exactly, so the --check self-test is unchanged.
class Settling {
public:
    double still_leg_ = 0.18, abort_leg_ = 0.25, abort_gyro_ = 0.15;
    double hold_timeout_ = 3.0, paused_timeout_ = 5.0, quiet_time_ = 0.2;
    Decision update(double now, double leg_speed, double gyro_speed) {
        if (!std::isfinite(now) || !std::isfinite(leg_speed) || !std::isfinite(gyro_speed)
                || leg_speed < 0.0 || gyro_speed < 0.0 || gyro_speed >= abort_gyro_
                || leg_speed >= abort_leg_ || (last_ >= 0.0 && now < last_))
            return Decision::Abort;
        if (holding_ && last_ >= 0.0) paused_ += now-last_;
        last_ = now;
        if (paused_ >= paused_timeout_) return Decision::Abort;
        if (leg_speed >= still_leg_) {
            if (!holding_) hold_since_ = now;
            holding_ = true;
            quiet_since_ = -1.0;
        }
        if (!holding_) return Decision::Continue;
        if (now-hold_since_ >= hold_timeout_) return Decision::Abort;
        if (leg_speed < still_leg_) {
            if (quiet_since_ < 0.0) quiet_since_ = now;
            if (now-quiet_since_ >= quiet_time_) {
                holding_ = false;
                return Decision::Continue;
            }
        }
        return Decision::Hold;
    }
private:
    bool holding_ = false;
    double hold_since_ = -1.0, quiet_since_ = -1.0, last_ = -1.0, paused_ = 0.0;
};
}
