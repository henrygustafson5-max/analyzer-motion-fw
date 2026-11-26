#include "motion/trapezoid.hpp"
#include "test_framework.hpp"

using fw::motion::ProfileLimits;
using fw::motion::TrapezoidProfile;

namespace {
constexpr std::uint32_t kHz = 10'000;
const ProfileLimits kLim{6000, 30000, 400};

struct RunStats {
    std::int32_t steps = 0;
    std::uint32_t ticks = 0;
    std::int32_t peak_v = 0;
    std::int32_t max_dv = 0;  // largest |delta v| between ticks, steps/s
    std::uint32_t max_steps_in_tick = 0;
};

RunStats run(TrapezoidProfile& p, std::uint32_t max_ticks = 10'000'000) {
    RunStats s;
    std::int32_t prev_v = p.velocity_steps_per_s();
    while (p.active() && s.ticks < max_ticks) {
        if (p.tick()) ++s.steps;
        ++s.ticks;
        const std::int32_t v = p.velocity_steps_per_s();
        if (v > s.peak_v) s.peak_v = v;
        if (p.active()) {
            const std::int32_t dv = v > prev_v ? v - prev_v : prev_v - v;
            if (dv > s.max_dv) s.max_dv = dv;
        }
        prev_v = v;
    }
    return s;
}
}  // namespace

TEST(profile_lands_on_exact_step_count) {
    for (std::int32_t d : {1, 2, 3, 7, 50, 799, 800, 4800, 9600, 123457}) {
        TrapezoidProfile p(kHz);
        CHECK(p.start(d, kLim));
        const RunStats s = run(p);
        CHECK_EQ(s.steps, d);
        CHECK_EQ(p.steps_done(), d);
        CHECK(!p.active());
    }
}

TEST(profile_respects_velocity_and_accel_limits) {
    TrapezoidProfile p(kHz);
    CHECK(p.start(50'000, kLim));
    const RunStats s = run(p);
    CHECK(s.peak_v <= kLim.max_velocity);
    CHECK(s.peak_v >= kLim.max_velocity - 1);  // long move reaches cruise
    // Per-tick velocity change must not exceed a/tick_hz (+1 for rounding).
    CHECK(s.max_dv <= kLim.acceleration / static_cast<std::int32_t>(kHz) + 1);
}

TEST(short_move_is_triangular) {
    TrapezoidProfile p(kHz);
    CHECK(p.start(200, kLim));
    const RunStats s = run(p);
    CHECK_EQ(s.steps, 200);
    CHECK(s.peak_v < kLim.max_velocity);  // never reaches cruise
}

TEST(move_time_close_to_ideal) {
    // Ideal trapezoid: t = d/v + v/a. For 9600 steps: 1.6 + 0.2 = 1.8 s.
    TrapezoidProfile p(kHz);
    CHECK(p.start(9600, kLim));
    const RunStats s = run(p);
    const double t = static_cast<double>(s.ticks) / kHz;
    CHECK(t > 1.75 && t < 1.90);
}

TEST(abort_decelerates_within_stopping_distance) {
    TrapezoidProfile p(kHz);
    CHECK(p.start(100'000, kLim));
    for (int i = 0; i < 5000; ++i) p.tick();  // well into cruise
    const std::int32_t at_abort = p.steps_done();
    const std::int32_t predicted = p.stopping_distance();
    p.abort();
    run(p);
    const std::int32_t travelled = p.steps_done() - at_abort;
    CHECK(travelled <= predicted + 2);
    CHECK(travelled > 0);
    CHECK(p.steps_done() < 100'000);
}

TEST(rejects_invalid_limits) {
    TrapezoidProfile p(kHz);
    CHECK(!p.start(100, ProfileLimits{0, 1000, 100}));
    CHECK(!p.start(100, ProfileLimits{1000, 0, 100}));
    CHECK(!p.start(100, ProfileLimits{1000, 1000, 2000}));   // min > max
    CHECK(!p.start(100, ProfileLimits{20000, 1000, 100}));   // > 1 step / tick
    CHECK(!p.start(-5, kLim));
    CHECK(p.start(0, kLim));
    CHECK(!p.active());
}
