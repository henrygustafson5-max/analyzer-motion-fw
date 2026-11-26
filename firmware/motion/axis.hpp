// A single closed-loop-monitored stepper axis.
//
// Owns: step generation (TrapezoidProfile), commanded position, two-pass
// homing against a home/index switch, soft travel limits, and stall
// detection (commanded position vs encoder following error).
//
// Axis::tick() must be called at the configured control rate. Everything
// else is a command that returns immediately; progress is observed through
// state().
#pragma once

#include <cstdint>

#include "hal/hal.hpp"
#include "motion/trapezoid.hpp"

namespace fw::motion {

enum class AxisState : std::uint8_t { Unhomed, Homing, Idle, Moving, Faulted };

enum class AxisFault : std::uint8_t {
    None,
    HomeNotFound,   // switch never seen within max travel, or stuck active
    Stall,          // following error exceeded threshold (missed steps / jam)
    EStop,          // emergency stop requested
};

enum class CmdResult : std::uint8_t { Ok, NotHomed, Busy, OutOfRange, Faulted, BadParam };

struct AxisConfig {
    const char* name;
    bool rotary;                     // rotary axes have no soft limits
    std::int32_t min_position;       // soft limits, steps (linear axes only)
    std::int32_t max_position;
    ProfileLimits move;
    ProfileLimits home_fast;
    ProfileLimits home_slow;
    bool home_toward_negative;       // direction of the home switch
    std::int32_t home_backoff_steps;
    std::int32_t home_max_travel_steps;
    std::int32_t stall_threshold_steps;
};

class Axis {
public:
    Axis(const AxisConfig& cfg, std::uint32_t tick_hz, hal::StepperDriver& driver,
         hal::DigitalInput& home_switch, hal::Encoder& encoder);

    // --- commands (non-blocking) ---
    CmdResult home();
    CmdResult move_to(std::int32_t target);
    CmdResult move_by(std::int32_t delta);
    void stop();                 // controlled decel, stays homed
    void emergency_stop();       // immediate stop, latches EStop fault
    void reset();                // clear fault -> Unhomed (position no longer trusted)

    // --- control loop ---
    void tick();

    // --- observation ---
    AxisState state() const { return state_; }
    AxisFault fault() const { return fault_; }
    bool is_homed() const { return state_ == AxisState::Idle || state_ == AxisState::Moving; }
    bool is_busy() const { return state_ == AxisState::Homing || state_ == AxisState::Moving; }
    std::int32_t position() const { return position_; }
    std::int32_t encoder_position() const { return encoder_.count(); }
    std::int32_t following_error() const { return position_ - encoder_.count(); }
    std::int32_t velocity() const;  // signed steps/s
    const AxisConfig& config() const { return cfg_; }

private:
    enum class HomePhase : std::uint8_t { SeekFast, BackOff, SeekSlow };

    void begin_motion(std::int32_t signed_distance, const ProfileLimits& limits);
    void enter_fault(AxisFault f);
    void tick_homing();
    void start_seek(const ProfileLimits& limits, std::int32_t max_travel);

    AxisConfig cfg_;
    hal::StepperDriver& driver_;
    hal::DigitalInput& home_switch_;
    hal::Encoder& encoder_;
    TrapezoidProfile profile_;

    AxisState state_ = AxisState::Unhomed;
    AxisFault fault_ = AxisFault::None;
    HomePhase home_phase_ = HomePhase::SeekFast;
    std::int32_t position_ = 0;
    bool dir_positive_ = true;
};

const char* to_string(AxisState s);
const char* to_string(AxisFault f);
const char* to_string(CmdResult r);

}  // namespace fw::motion
