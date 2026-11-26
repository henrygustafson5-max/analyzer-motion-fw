#include "plant.hpp"

namespace sim {

void SimMotor::step() {
    ++commanded_steps_;
    const std::uint64_t now = clk_.tick;
    bool lost = !enabled_;

    if (faults_.jam_after_steps >= 0 && commanded_steps_ > faults_.jam_after_steps) lost = true;

    if (!lost && faults_.pull_out_steps_per_s > 0 && has_stepped_) {
        // Step interval shorter than the motor can follow -> rotor slips.
        const std::uint64_t min_interval =
            (clk_.hz + static_cast<std::uint32_t>(faults_.pull_out_steps_per_s) - 1) /
            static_cast<std::uint32_t>(faults_.pull_out_steps_per_s);
        if (now - last_step_tick_ < min_interval) lost = true;
    }

    const std::int32_t next = true_pos_ + (dir_positive_ ? 1 : -1);
    if (!lost && faults_.has_hard_stops && (next < faults_.hard_min || next > faults_.hard_max)) {
        lost = true;
    }

    last_step_tick_ = now;
    has_stepped_ = true;
    if (lost) {
        ++lost_steps_;
        return;
    }
    true_pos_ = next;
}

}  // namespace sim
