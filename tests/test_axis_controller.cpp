#include <memory>

#include "app/carousel_controller.hpp"
#include "app/instrument_config.hpp"
#include "motion/axis.hpp"
#include "plant.hpp"
#include "test_framework.hpp"

using namespace fw;
using motion::AxisFault;
using motion::AxisState;
using motion::CmdResult;

namespace {
constexpr std::uint32_t kHz = config::kTickHz;

struct ZRig {
    sim::Clock clk{kHz};
    sim::SimMotor motor;
    sim::LinearHomeSwitch sw;
    motion::Axis axis;
    explicit ZRig(std::int32_t start, sim::MotorFaults f = {})
        : motor(clk, start, f), sw(motor, 0), axis(config::z_axis(), kHz, motor, sw, motor) {}
    void run_until_settled(std::uint32_t max_ticks = 30 * kHz) {
        for (std::uint32_t i = 0; i < max_ticks && axis.is_busy(); ++i) { ++clk.tick; axis.tick(); }
    }
};

struct Rig {
    sim::Clock clk{kHz};
    sim::SimMotor car_motor;
    sim::SimMotor z_motor;
    sim::RotaryIndexSwitch car_sw;
    sim::LinearHomeSwitch z_sw;
    motion::Axis car;
    motion::Axis z;
    app::CarouselController ctrl;
    std::uint64_t interlock_violations = 0;

    Rig(std::int32_t car0, std::int32_t z0)
        : car_motor(clk, car0), z_motor(clk, z0, hard_stops()),
          car_sw(car_motor, config::kCarouselStepsPerRev, 50), z_sw(z_motor, 0),
          car(config::carousel_axis(), kHz, car_motor, car_sw, car_motor),
          z(config::z_axis(), kHz, z_motor, z_sw, z_motor),
          ctrl(config::carousel_controller(), car, z) {}

    static sim::MotorFaults hard_stops() {
        sim::MotorFaults f;
        f.has_hard_stops = true;
        f.hard_min = -300;
        f.hard_max = config::kZTravel + 300;
        return f;
    }

    void step(std::uint32_t n = 1) {
        for (std::uint32_t i = 0; i < n; ++i) {
            ++clk.tick;
            const std::int32_t car_before = car_motor.true_position();
            ctrl.tick();
            // Independent physical check: did the carousel move while the probe was down?
            if (car_motor.true_position() != car_before &&
                z_motor.true_position() > config::kZSafeHeight) {
                ++interlock_violations;
            }
        }
    }
    bool run_until(app::CtrlState s, std::uint32_t max_ticks = 60 * kHz) {
        for (std::uint32_t i = 0; i < max_ticks; ++i) {
            if (ctrl.state() == s) return true;
            step();
        }
        return ctrl.state() == s;
    }
    std::int32_t carousel_true_slot_offset(std::uint8_t slot) {
        // physical position relative to the index flag, mod one rev
        std::int32_t p = (car_motor.true_position() - home_true_) % config::kCarouselStepsPerRev;
        if (p < 0) p += config::kCarouselStepsPerRev;
        return p - slot * config::kStepsPerSlot;
    }
    std::int32_t home_true_ = 0;
};
}  // namespace

TEST(z_homes_from_any_start_position) {
    for (std::int32_t start : {1, 400, 5000, 15999, -100}) {
        ZRig r(start);
        CHECK(r.axis.home() == CmdResult::Ok);
        r.run_until_settled();
        CHECK(r.axis.state() == AxisState::Idle);
        CHECK_EQ(r.axis.position(), 0);
        // Physically within one step of the switch edge.
        CHECK(r.motor.true_position() <= 0 && r.motor.true_position() >= -1);
    }
}

TEST(z_home_not_found_when_switch_broken) {
    sim::MotorFaults f;
    f.has_hard_stops = true;
    f.hard_min = -300;
    f.hard_max = 16300;
    ZRig r(8000, f);
    r.sw.broken = true;
    r.axis.home();
    r.run_until_settled(60 * kHz);
    CHECK(r.axis.state() == AxisState::Faulted);
    // Driving into the hard stop shows up as a stall before travel runs out.
    CHECK(r.axis.fault() == AxisFault::Stall || r.axis.fault() == AxisFault::HomeNotFound);
}

TEST(z_home_fault_when_switch_stuck) {
    ZRig r(8000);
    r.sw.stuck_active = true;
    r.axis.home();
    r.run_until_settled();
    CHECK(r.axis.state() == AxisState::Faulted);
    CHECK(r.axis.fault() == AxisFault::HomeNotFound);
}

TEST(axis_rejects_commands_when_unhomed_or_out_of_range) {
    ZRig r(5000);
    CHECK(r.axis.move_to(100) == CmdResult::NotHomed);
    r.axis.home();
    r.run_until_settled();
    CHECK(r.axis.move_to(-1) == CmdResult::OutOfRange);
    CHECK(r.axis.move_to(config::kZTravel + 1) == CmdResult::OutOfRange);
    CHECK(r.axis.move_to(4000) == CmdResult::Ok);
    CHECK(r.axis.move_to(100) == CmdResult::Busy);
    r.run_until_settled();
    CHECK_EQ(r.axis.position(), 4000);
    CHECK_EQ(r.axis.encoder_position(), 4000);
}

TEST(axis_detects_stall_on_jam) {
    ZRig r(3000);
    r.axis.home();
    r.run_until_settled();
    r.motor.faults().jam_after_steps = r.motor.commanded_steps() + 1000;
    CHECK(r.axis.move_to(12000) == CmdResult::Ok);
    r.run_until_settled();
    CHECK(r.axis.state() == AxisState::Faulted);
    CHECK(r.axis.fault() == AxisFault::Stall);
    // Detected within the threshold: no more than threshold+1 steps lost.
    CHECK(r.motor.lost_steps() <= config::z_axis().stall_threshold_steps + 1);
    CHECK(r.axis.move_to(0) == CmdResult::Faulted);
    r.axis.reset();
    CHECK(r.axis.state() == AxisState::Unhomed);
}

TEST(carousel_shortest_path) {
    Rig r(1234, 6000);
    CHECK(r.ctrl.home());
    CHECK(r.run_until(app::CtrlState::Ready));
    // From slot 0: slot 1 is +800, slot 11 is -800, slot 6 is half a turn.
    CHECK_EQ(r.ctrl.carousel_delta_to(1), 800);
    CHECK_EQ(r.ctrl.carousel_delta_to(11), -800);
    CHECK_EQ(r.ctrl.carousel_delta_to(6), 4800);
    CHECK_EQ(r.ctrl.carousel_delta_to(0), 0);
}

TEST(controller_runs_samples_and_respects_interlock) {
    Rig r(7777, 9000);
    CHECK(r.ctrl.enqueue_sample(3) == app::EnqueueResult::NotReady);
    CHECK(r.ctrl.home());
    CHECK(r.run_until(app::CtrlState::Ready));
    r.home_true_ = r.car_motor.true_position() - r.car.encoder_position();

    const std::uint8_t slots[] = {3, 11, 0, 6, 5};
    for (auto s : slots) CHECK(r.ctrl.enqueue_sample(s) == app::EnqueueResult::Ok);
    CHECK(r.ctrl.enqueue_sample(12) == app::EnqueueResult::BadSlot);

    int completed = 0;
    app::Event e{};
    for (std::uint32_t i = 0; i < 120 * kHz && completed < 5; ++i) {
        r.step();
        while (r.ctrl.pop_event(e)) {
            if (e.type == app::EventType::SampleComplete) {
                CHECK_EQ(e.slot, slots[completed]);
                // Physically parked at that slot (within encoder resolution).
                CHECK_EQ(r.carousel_true_slot_offset(e.slot), 0);
                ++completed;
            }
        }
    }
    CHECK_EQ(completed, 5);
    CHECK(r.ctrl.state() == app::CtrlState::Ready);
    CHECK_EQ(r.interlock_violations, 0u);
    CHECK_EQ(r.car_motor.lost_steps(), 0);
    CHECK_EQ(r.z_motor.lost_steps(), 0);
}

TEST(controller_estop_halts_and_requires_rehome) {
    Rig r(100, 9000);
    r.ctrl.home();
    CHECK(r.run_until(app::CtrlState::Ready));
    r.ctrl.enqueue_sample(6);
    r.ctrl.enqueue_sample(2);
    CHECK(r.run_until(app::CtrlState::Rotating));
    r.step(500);
    r.ctrl.emergency_stop();
    const std::int32_t frozen = r.car_motor.true_position();
    r.step(1000);
    CHECK_EQ(r.car_motor.true_position(), frozen);  // nothing moves after e-stop
    CHECK(r.ctrl.state() == app::CtrlState::Faulted);
    CHECK(r.ctrl.fault() == app::CtrlFault::EStop);
    CHECK_EQ(r.ctrl.queued(), 0u);
    CHECK(!r.ctrl.home());                             // must reset first
    r.ctrl.reset();
    CHECK(r.ctrl.enqueue_sample(1) == app::EnqueueResult::NotReady);
    CHECK(r.ctrl.home());
    CHECK(r.run_until(app::CtrlState::Ready));
}

TEST(controller_reports_axis_stall_as_root_cause) {
    Rig r(500, 9000);
    r.ctrl.home();
    CHECK(r.run_until(app::CtrlState::Ready));
    r.car_motor.faults().jam_after_steps = r.car_motor.commanded_steps() + 1500;
    r.ctrl.enqueue_sample(6);
    CHECK(r.run_until(app::CtrlState::Faulted));
    CHECK(r.ctrl.fault() == app::CtrlFault::CarouselAxis);
    CHECK(r.car.fault() == AxisFault::Stall);   // axis keeps its own code
    CHECK(r.z.fault() == AxisFault::EStop);     // healthy axis was halted
}
