// Sample-carousel workflow controller.
//
// Models the sample-handling subsystem of a bench-top analyzer: a rotary
// carousel of sample cups and a vertical (Z) pipette axis. For each queued
// slot the controller:
//
//     rotate carousel -> lower pipette -> dwell (aspirate) -> raise pipette
//
// Safety interlock: the carousel may only rotate while the pipette is at or
// above its safe height. This is enforced twice -- before a carousel move is
// commanded, and continuously in tick() against encoder feedback -- so a
// logic bug or a drifting Z axis cannot crash the probe into a rotating cup.
#pragma once

#include <cstdint>

#include "motion/axis.hpp"
#include "util/ring_buffer.hpp"

namespace fw::app {

enum class CtrlState : std::uint8_t {
    Unhomed,
    HomingZ,
    HomingCarousel,
    Ready,
    Rotating,
    Lowering,
    Dwelling,
    Raising,
    Faulted,
};

enum class CtrlFault : std::uint8_t { None, ZAxis, CarouselAxis, Interlock, EStop };

enum class EnqueueResult : std::uint8_t { Ok, NotReady, BadSlot, QueueFull };

enum class EventType : std::uint8_t { HomeComplete, SampleComplete, Fault };

struct Event {
    EventType type;
    std::uint8_t slot;
    CtrlFault fault;
    std::uint32_t duration_ticks;  // SampleComplete: cycle time for that slot
};

struct CarouselConfig {
    std::uint32_t tick_hz;
    std::uint8_t slot_count;
    std::int32_t steps_per_slot;
    std::int32_t z_safe_height;     // Z positions <= this are "up" (clear of cups)
    std::int32_t z_sample_depth;    // Z position for aspiration
    std::uint32_t dwell_ticks;
};

class CarouselController {
public:
    CarouselController(const CarouselConfig& cfg, motion::Axis& carousel, motion::Axis& z);

    // --- commands ---
    bool home();                                  // false if busy/faulted
    EnqueueResult enqueue_sample(std::uint8_t slot);
    void emergency_stop();
    void reset();                                 // clear faults -> Unhomed

    // --- control loop: call at cfg.tick_hz (ticks both axes) ---
    void tick();

    // --- observation ---
    CtrlState state() const { return state_; }
    CtrlFault fault() const { return fault_; }
    std::uint8_t current_slot() const { return active_slot_; }
    std::size_t queued() const { return queue_.size(); }
    bool pop_event(Event& e) { return events_.pop(e); }

    // Signed shortest-path delta (steps) from the carousel's current
    // position to the given slot. Exposed for testing.
    std::int32_t carousel_delta_to(std::uint8_t slot) const;

private:
    void enter_fault(CtrlFault f);
    void start_next_sample();
    void emit(EventType t, std::uint8_t slot, std::uint32_t duration);

    CarouselConfig cfg_;
    motion::Axis& carousel_;
    motion::Axis& z_;

    CtrlState state_ = CtrlState::Unhomed;
    CtrlFault fault_ = CtrlFault::None;
    util::RingBuffer<std::uint8_t, 16> queue_;
    util::RingBuffer<Event, 32> events_;

    std::uint8_t active_slot_ = 0;
    std::uint32_t now_ = 0;
    std::uint32_t sample_start_ = 0;
    std::uint32_t dwell_until_ = 0;
};

const char* to_string(CtrlState s);
const char* to_string(CtrlFault f);

}  // namespace fw::app
