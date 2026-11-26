#include "motion/trapezoid.hpp"

namespace fw::motion {

bool TrapezoidProfile::start(std::int32_t distance_steps, const ProfileLimits& limits) {
    active_ = false;
    aborting_ = false;
    v_ = 0;
    frac_ = 0;
    steps_done_ = 0;
    steps_target_ = 0;

    const std::int64_t hz = static_cast<std::int64_t>(tick_hz_);
    if (hz <= 0 || distance_steps < 0) return false;
    if (limits.acceleration <= 0 || limits.min_velocity <= 0) return false;
    if (limits.min_velocity > limits.max_velocity) return false;
    // A step generator driven by the tick can emit at most one step per tick.
    if (limits.max_velocity >= hz) return false;

    v_max_ = (static_cast<std::int64_t>(limits.max_velocity) << kFracBits) / hz;
    v_min_ = (static_cast<std::int64_t>(limits.min_velocity) << kFracBits) / hz;
    a_ = (static_cast<std::int64_t>(limits.acceleration) << kFracBits) / (hz * hz);
    if (a_ < 1) a_ = 1;
    if (v_min_ < 1) v_min_ = 1;

    steps_target_ = distance_steps;
    if (distance_steps == 0) return true;  // nothing to do, but valid

    v_ = v_min_;  // steppers can start instantly at a low "pull-in" speed
    active_ = true;
    return true;
}

void TrapezoidProfile::abort() {
    if (active_) aborting_ = true;
}

bool TrapezoidProfile::tick() {
    if (!active_) return false;

    const std::int64_t remaining_q =
        (static_cast<std::int64_t>(steps_target_ - steps_done_) << kFracBits) - frac_;

    // Distance to stop from v with constant decel a, in Q32 steps:
    //   n = v / a ticks,  d = v * n / 2
    const std::int64_t stop_q = (v_ / a_) * v_ / 2;

    if (aborting_ || remaining_q <= stop_q + v_) {
        v_ -= a_;
        if (v_ < v_min_) v_ = v_min_;
    } else if (v_ < v_max_) {
        v_ += a_;
        if (v_ > v_max_) v_ = v_max_;
    }

    bool step = false;
    frac_ += v_;
    if (frac_ >= kOne) {
        frac_ -= kOne;
        ++steps_done_;
        step = true;
    }

    if (steps_done_ >= steps_target_ || (aborting_ && v_ <= v_min_)) {
        active_ = false;
        aborting_ = false;
        v_ = 0;
        frac_ = 0;
    }
    return step;
}

std::int32_t TrapezoidProfile::velocity_steps_per_s() const {
    if (!active_) return 0;
    return static_cast<std::int32_t>((v_ * static_cast<std::int64_t>(tick_hz_)) >> kFracBits);
}

std::int32_t TrapezoidProfile::stopping_distance() const {
    if (!active_) return 0;
    const std::int64_t stop_q = (v_ / a_) * v_ / 2;
    return static_cast<std::int32_t>((stop_q + kOne - 1) >> kFracBits);
}

}  // namespace fw::motion
