#include "motion/axis.hpp"

namespace fw::motion {

namespace {
std::int32_t iabs(std::int32_t v) { return v < 0 ? -v : v; }
}  // namespace

Axis::Axis(const AxisConfig& cfg, std::uint32_t tick_hz, hal::StepperDriver& driver,
           hal::DigitalInput& home_switch, hal::Encoder& encoder)
    : cfg_(cfg), driver_(driver), home_switch_(home_switch), encoder_(encoder), profile_(tick_hz) {
    position_ = encoder_.count();  // unhomed, but keep following error meaningful
    driver_.enable(true);
}

CmdResult Axis::home() {
    if (state_ == AxisState::Faulted) return CmdResult::Faulted;
    if (is_busy()) return CmdResult::Busy;

    // Re-sync commanded position to feedback so following error starts at 0.
    position_ = encoder_.count();
    state_ = AxisState::Homing;

    if (home_switch_.read()) {
        // Already sitting on the switch: skip straight to backing off.
        home_phase_ = HomePhase::BackOff;
        const std::int32_t away = cfg_.home_toward_negative ? cfg_.home_backoff_steps
                                                            : -cfg_.home_backoff_steps;
        begin_motion(away, cfg_.home_slow);
    } else {
        home_phase_ = HomePhase::SeekFast;
        start_seek(cfg_.home_fast, cfg_.home_max_travel_steps);
    }
    return CmdResult::Ok;
}

CmdResult Axis::move_to(std::int32_t target) {
    if (state_ == AxisState::Faulted) return CmdResult::Faulted;
    if (state_ == AxisState::Unhomed) return CmdResult::NotHomed;
    if (is_busy()) return CmdResult::Busy;
    if (!cfg_.rotary && (target < cfg_.min_position || target > cfg_.max_position)) {
        return CmdResult::OutOfRange;
    }
    if (target == position_) return CmdResult::Ok;
    begin_motion(target - position_, cfg_.move);
    state_ = AxisState::Moving;
    return CmdResult::Ok;
}

CmdResult Axis::move_by(std::int32_t delta) {
    return move_to(position_ + delta);
}

void Axis::stop() {
    if (state_ == AxisState::Moving) profile_.abort();
}

void Axis::emergency_stop() {
    enter_fault(AxisFault::EStop);
}

void Axis::reset() {
    profile_.stop_now();
    fault_ = AxisFault::None;
    state_ = AxisState::Unhomed;
}

void Axis::begin_motion(std::int32_t signed_distance, const ProfileLimits& limits) {
    dir_positive_ = signed_distance >= 0;
    driver_.set_direction(dir_positive_);
    profile_.start(iabs(signed_distance), limits);
}

void Axis::start_seek(const ProfileLimits& limits, std::int32_t max_travel) {
    begin_motion(cfg_.home_toward_negative ? -max_travel : max_travel, limits);
}

void Axis::enter_fault(AxisFault f) {
    profile_.stop_now();
    fault_ = f;
    state_ = AxisState::Faulted;
}

void Axis::tick() {
    if (state_ != AxisState::Moving && state_ != AxisState::Homing) return;

    if (profile_.tick()) {
        driver_.step();
        position_ += dir_positive_ ? 1 : -1;
    }

    // Stall detection: the encoder should track every commanded step.
    if (iabs(following_error()) > cfg_.stall_threshold_steps) {
        enter_fault(AxisFault::Stall);
        return;
    }

    if (state_ == AxisState::Homing) {
        tick_homing();
    } else if (!profile_.active()) {
        state_ = AxisState::Idle;
    }
}

void Axis::tick_homing() {
    const bool sw = home_switch_.read();
    switch (home_phase_) {
        case HomePhase::SeekFast:
            if (sw) {
                profile_.stop_now();
                home_phase_ = HomePhase::BackOff;
                const std::int32_t away = cfg_.home_toward_negative ? cfg_.home_backoff_steps
                                                                    : -cfg_.home_backoff_steps;
                begin_motion(away, cfg_.home_slow);
            } else if (!profile_.active()) {
                enter_fault(AxisFault::HomeNotFound);
            }
            break;

        case HomePhase::BackOff:
            if (!profile_.active()) {
                if (sw) {  // still active after backing off: switch stuck or wired wrong
                    enter_fault(AxisFault::HomeNotFound);
                } else {
                    home_phase_ = HomePhase::SeekSlow;
                    start_seek(cfg_.home_slow, 2 * cfg_.home_backoff_steps);
                }
            }
            break;

        case HomePhase::SeekSlow:
            if (sw) {
                profile_.stop_now();
                encoder_.zero();
                position_ = 0;
                state_ = AxisState::Idle;
            } else if (!profile_.active()) {
                enter_fault(AxisFault::HomeNotFound);
            }
            break;
    }
}

std::int32_t Axis::velocity() const {
    const std::int32_t v = profile_.velocity_steps_per_s();
    return dir_positive_ ? v : -v;
}

const char* to_string(AxisState s) {
    switch (s) {
        case AxisState::Unhomed: return "UNHOMED";
        case AxisState::Homing: return "HOMING";
        case AxisState::Idle: return "IDLE";
        case AxisState::Moving: return "MOVING";
        case AxisState::Faulted: return "FAULTED";
    }
    return "?";
}

const char* to_string(AxisFault f) {
    switch (f) {
        case AxisFault::None: return "NONE";
        case AxisFault::HomeNotFound: return "HOME_NOT_FOUND";
        case AxisFault::Stall: return "STALL";
        case AxisFault::EStop: return "ESTOP";
    }
    return "?";
}

const char* to_string(CmdResult r) {
    switch (r) {
        case CmdResult::Ok: return "OK";
        case CmdResult::NotHomed: return "NOT_HOMED";
        case CmdResult::Busy: return "BUSY";
        case CmdResult::OutOfRange: return "OUT_OF_RANGE";
        case CmdResult::Faulted: return "FAULTED";
        case CmdResult::BadParam: return "BAD_PARAM";
    }
    return "?";
}

}  // namespace fw::motion
