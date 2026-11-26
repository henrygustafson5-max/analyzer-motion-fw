#include "app/carousel_controller.hpp"

namespace fw::app {

using motion::AxisState;
using motion::CmdResult;

CarouselController::CarouselController(const CarouselConfig& cfg, motion::Axis& carousel,
                                       motion::Axis& z)
    : cfg_(cfg), carousel_(carousel), z_(z) {}

bool CarouselController::home() {
    if (state_ != CtrlState::Unhomed && state_ != CtrlState::Ready) return false;
    // Z first: the probe must be raised clear of the cups before anything rotates.
    if (z_.home() != CmdResult::Ok) return false;
    state_ = CtrlState::HomingZ;
    return true;
}

EnqueueResult CarouselController::enqueue_sample(std::uint8_t slot) {
    switch (state_) {
        case CtrlState::Unhomed:
        case CtrlState::HomingZ:
        case CtrlState::HomingCarousel:
        case CtrlState::Faulted:
            return EnqueueResult::NotReady;
        default:
            break;
    }
    if (slot >= cfg_.slot_count) return EnqueueResult::BadSlot;
    return queue_.push(slot) ? EnqueueResult::Ok : EnqueueResult::QueueFull;
}

void CarouselController::emergency_stop() {
    enter_fault(CtrlFault::EStop);
}

void CarouselController::reset() {
    carousel_.reset();
    z_.reset();
    queue_.clear();
    fault_ = CtrlFault::None;
    state_ = CtrlState::Unhomed;
}

std::int32_t CarouselController::carousel_delta_to(std::uint8_t slot) const {
    const std::int32_t rev = static_cast<std::int32_t>(cfg_.slot_count) * cfg_.steps_per_slot;
    std::int32_t cur = carousel_.position() % rev;
    if (cur < 0) cur += rev;
    std::int32_t d = static_cast<std::int32_t>(slot) * cfg_.steps_per_slot - cur;
    if (d > rev / 2) d -= rev;
    if (d <= -rev / 2) d += rev;
    return d;
}

void CarouselController::emit(EventType t, std::uint8_t slot, std::uint32_t duration) {
    // If the host is not draining events we drop the newest rather than block
    // the control loop.
    events_.push(Event{t, slot, fault_, duration});
}

void CarouselController::enter_fault(CtrlFault f) {
    if (state_ == CtrlState::Faulted) return;  // keep the root cause
    // Halt everything that is still healthy; leave a faulted axis's own code intact.
    if (carousel_.state() != AxisState::Faulted) carousel_.emergency_stop();
    if (z_.state() != AxisState::Faulted) z_.emergency_stop();
    queue_.clear();
    fault_ = f;
    state_ = CtrlState::Faulted;
    emit(EventType::Fault, active_slot_, 0);
}

void CarouselController::start_next_sample() {
    std::uint8_t slot = 0;
    if (!queue_.pop(slot)) {
        state_ = CtrlState::Ready;
        return;
    }
    active_slot_ = slot;
    sample_start_ = now_;

    // Interlock (command-time check).
    if (z_.state() != AxisState::Idle || z_.position() > cfg_.z_safe_height) {
        enter_fault(CtrlFault::Interlock);
        return;
    }

    const std::int32_t delta = carousel_delta_to(slot);
    if (delta == 0) {
        if (z_.move_to(cfg_.z_sample_depth) != CmdResult::Ok) {
            enter_fault(CtrlFault::ZAxis);
            return;
        }
        state_ = CtrlState::Lowering;
        return;
    }
    if (carousel_.move_by(delta) != CmdResult::Ok) {
        enter_fault(CtrlFault::CarouselAxis);
        return;
    }
    state_ = CtrlState::Rotating;
}

void CarouselController::tick() {
    ++now_;
    carousel_.tick();
    z_.tick();

    if (state_ == CtrlState::Faulted) return;

    if (z_.state() == AxisState::Faulted) {
        enter_fault(CtrlFault::ZAxis);
        return;
    }
    if (carousel_.state() == AxisState::Faulted) {
        enter_fault(CtrlFault::CarouselAxis);
        return;
    }

    // Interlock (continuous check against feedback, not commanded position).
    if (carousel_.is_busy() && z_.encoder_position() > cfg_.z_safe_height) {
        enter_fault(CtrlFault::Interlock);
        return;
    }

    switch (state_) {
        case CtrlState::HomingZ:
            if (z_.state() == AxisState::Idle) {
                if (carousel_.home() != CmdResult::Ok) {
                    enter_fault(CtrlFault::CarouselAxis);
                    return;
                }
                state_ = CtrlState::HomingCarousel;
            }
            break;

        case CtrlState::HomingCarousel:
            if (carousel_.state() == AxisState::Idle) {
                state_ = CtrlState::Ready;
                emit(EventType::HomeComplete, 0, 0);
            }
            break;

        case CtrlState::Ready:
            if (!queue_.empty()) start_next_sample();
            break;

        case CtrlState::Rotating:
            if (carousel_.state() == AxisState::Idle) {
                if (z_.move_to(cfg_.z_sample_depth) != CmdResult::Ok) {
                    enter_fault(CtrlFault::ZAxis);
                    return;
                }
                state_ = CtrlState::Lowering;
            }
            break;

        case CtrlState::Lowering:
            if (z_.state() == AxisState::Idle) {
                dwell_until_ = now_ + cfg_.dwell_ticks;
                state_ = CtrlState::Dwelling;
            }
            break;

        case CtrlState::Dwelling:
            if (static_cast<std::int32_t>(now_ - dwell_until_) >= 0) {
                if (z_.move_to(0) != CmdResult::Ok) {
                    enter_fault(CtrlFault::ZAxis);
                    return;
                }
                state_ = CtrlState::Raising;
            }
            break;

        case CtrlState::Raising:
            if (z_.state() == AxisState::Idle) {
                emit(EventType::SampleComplete, active_slot_, now_ - sample_start_);
                start_next_sample();
            }
            break;

        case CtrlState::Unhomed:
        case CtrlState::Faulted:
            break;
    }
}

const char* to_string(CtrlState s) {
    switch (s) {
        case CtrlState::Unhomed: return "UNHOMED";
        case CtrlState::HomingZ: return "HOMING_Z";
        case CtrlState::HomingCarousel: return "HOMING_CAROUSEL";
        case CtrlState::Ready: return "READY";
        case CtrlState::Rotating: return "ROTATING";
        case CtrlState::Lowering: return "LOWERING";
        case CtrlState::Dwelling: return "DWELLING";
        case CtrlState::Raising: return "RAISING";
        case CtrlState::Faulted: return "FAULTED";
    }
    return "?";
}

const char* to_string(CtrlFault f) {
    switch (f) {
        case CtrlFault::None: return "NONE";
        case CtrlFault::ZAxis: return "Z_AXIS";
        case CtrlFault::CarouselAxis: return "CAROUSEL_AXIS";
        case CtrlFault::Interlock: return "INTERLOCK";
        case CtrlFault::EStop: return "ESTOP";
    }
    return "?";
}

}  // namespace fw::app
