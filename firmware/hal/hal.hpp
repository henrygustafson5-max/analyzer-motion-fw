// Hardware abstraction layer.
//
// The firmware core only talks to hardware through these interfaces. On a
// real target they are backed by GPIO / timer / quadrature-encoder
// peripherals; in this repo they are backed by a plant simulation (sim/).
//
// Rules for implementations:
//   * All methods are called from the control-loop tick (ISR context on
//     target), so they must be non-blocking and allocation-free.
#pragma once

#include <cstdint>

namespace fw::hal {

// Step/direction stepper driver (e.g. TMC2209, DRV8825).
class StepperDriver {
public:
    virtual ~StepperDriver() = default;
    virtual void enable(bool on) = 0;
    // true = positive direction. Must be set before step() is called.
    virtual void set_direction(bool positive) = 0;
    // Emit exactly one step pulse.
    virtual void step() = 0;
};

// Digital input such as a home/index flag or limit switch.
// read() returns true when the switch is *active* (polarity handled by impl).
class DigitalInput {
public:
    virtual ~DigitalInput() = default;
    virtual bool read() const = 0;
};

// Incremental position feedback, scaled to motor steps.
class Encoder {
public:
    virtual ~Encoder() = default;
    virtual std::int32_t count() const = 0;
    virtual void zero() = 0;
};

}  // namespace fw::hal
