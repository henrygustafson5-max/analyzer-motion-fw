// Online trapezoidal velocity-profile step generator.
//
// Runs once per control tick and answers one question: "do I emit a step
// pulse this tick?" Velocity, acceleration and position are held in Q32.32
// fixed point (int64) so the generator is deterministic, has no floating
// point in the ISR, and lands on the target step count *exactly*.
//
// "Online" means the decel point is not precomputed: every tick the
// generator compares the distance remaining against the distance needed to
// stop from the current velocity. That handles short (triangular) moves,
// long (trapezoidal) moves and mid-move aborts with the same code path.
#pragma once

#include <cstdint>

namespace fw::motion {

struct ProfileLimits {
    std::int32_t max_velocity;      // steps / s
    std::int32_t acceleration;      // steps / s^2 (also used for decel)
    std::int32_t min_velocity;      // steps / s, creep speed for final approach
};

class TrapezoidProfile {
public:
    static constexpr int kFracBits = 32;
    static constexpr std::int64_t kOne = std::int64_t{1} << kFracBits;

    explicit TrapezoidProfile(std::uint32_t tick_hz) : tick_hz_(tick_hz) {}

    // Start a move of |distance| steps. Returns false if limits are invalid.
    bool start(std::int32_t distance_steps, const ProfileLimits& limits);

    // Request a controlled stop (decelerate at the configured rate).
    // The move ends early; steps_done() reports where it actually stopped.
    void abort();

    // Stop immediately with no decel ramp (switch hit, e-stop, stall).
    void stop_now() { active_ = false; aborting_ = false; v_ = 0; frac_ = 0; }

    // Advance one tick. Returns true if a step pulse must be emitted.
    bool tick();

    bool active() const { return active_; }
    std::int32_t steps_done() const { return steps_done_; }
    std::int32_t steps_target() const { return steps_target_; }

    // Current speed in steps/s (for telemetry only; not used by the ISR path).
    std::int32_t velocity_steps_per_s() const;

    // Distance (steps, rounded up) needed to stop from the current speed.
    std::int32_t stopping_distance() const;

private:
    std::uint32_t tick_hz_;
    bool active_ = false;
    bool aborting_ = false;

    std::int64_t v_ = 0;       // Q32 steps/tick
    std::int64_t v_max_ = 0;   // Q32 steps/tick
    std::int64_t v_min_ = 0;   // Q32 steps/tick
    std::int64_t a_ = 0;       // Q32 steps/tick^2
    std::int64_t frac_ = 0;    // Q32 sub-step position accumulator

    std::int32_t steps_target_ = 0;
    std::int32_t steps_done_ = 0;
};

}  // namespace fw::motion
