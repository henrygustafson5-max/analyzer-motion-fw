// Plant models for host-side simulation: a stepper motor + load with
// encoder feedback, and home/index switches. Each model can have faults
// injected so firmware fault handling can be exercised without hardware.
#pragma once

#include <cstdint>

#include "hal/hal.hpp"

namespace sim {

// Shared simulation clock (ticks at the firmware control rate).
struct Clock {
    std::uint32_t hz;
    std::uint64_t tick = 0;
};

struct MotorFaults {
    // After this many commanded steps, the load jams and stops moving. <0 = off.
    std::int64_t jam_after_steps = -1;
    // Max step rate the motor can follow under load (pull-out). Steps that
    // arrive faster than this are lost. 0 = unlimited.
    std::int32_t pull_out_steps_per_s = 0;
    // Hard mechanical stops (linear axes). Steps beyond these are lost.
    bool has_hard_stops = false;
    std::int32_t hard_min = 0;
    std::int32_t hard_max = 0;
};

class SimMotor final : public fw::hal::StepperDriver, public fw::hal::Encoder {
public:
    SimMotor(const Clock& clk, std::int32_t initial_position, MotorFaults faults = {})
        : clk_(clk), true_pos_(initial_position), faults_(faults) {}

    // StepperDriver
    void enable(bool on) override { enabled_ = on; }
    void set_direction(bool positive) override { dir_positive_ = positive; }
    void step() override;

    // Encoder (reads the *actual* load position)
    std::int32_t count() const override { return true_pos_ - zero_ref_; }
    void zero() override { zero_ref_ = true_pos_; }

    // Simulation-side observation / control
    std::int32_t true_position() const { return true_pos_; }
    std::int64_t commanded_steps() const { return commanded_steps_; }
    std::int64_t lost_steps() const { return lost_steps_; }
    MotorFaults& faults() { return faults_; }

private:
    const Clock& clk_;
    std::int32_t true_pos_;
    std::int32_t zero_ref_ = 0;
    MotorFaults faults_;
    bool enabled_ = false;
    bool dir_positive_ = true;
    std::int64_t commanded_steps_ = 0;
    std::int64_t lost_steps_ = 0;
    std::uint64_t last_step_tick_ = 0;
    bool has_stepped_ = false;
};

// Linear-axis home switch: active when the load is at or beyond `trigger`
// on the negative side.
class LinearHomeSwitch final : public fw::hal::DigitalInput {
public:
    LinearHomeSwitch(const SimMotor& m, std::int32_t trigger) : m_(m), trigger_(trigger) {}
    bool read() const override {
        if (broken) return false;
        if (stuck_active) return true;
        return m_.true_position() <= trigger_;
    }
    bool broken = false;
    bool stuck_active = false;

private:
    const SimMotor& m_;
    std::int32_t trigger_;
};

// Rotary index flag: active for `width` steps once per revolution.
class RotaryIndexSwitch final : public fw::hal::DigitalInput {
public:
    RotaryIndexSwitch(const SimMotor& m, std::int32_t steps_per_rev, std::int32_t width)
        : m_(m), rev_(steps_per_rev), width_(width) {}
    bool read() const override {
        if (broken) return false;
        std::int32_t p = m_.true_position() % rev_;
        if (p < 0) p += rev_;
        return p < width_;
    }
    bool broken = false;

private:
    const SimMotor& m_;
    std::int32_t rev_;
    std::int32_t width_;
};

}  // namespace sim
