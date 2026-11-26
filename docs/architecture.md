# Architecture

## Layers

```mermaid
flowchart TB
    host["Host PC / instrument UI"] -- "framed serial (CRC-16)" --> link
    subgraph fw["Firmware (no heap, no exceptions, no RTTI)"]
        link["protocol::HostLink<br/>frame parser + dispatcher"]
        ctrl["app::CarouselController<br/>workflow state machine + interlock"]
        ax1["motion::Axis (carousel)"]
        ax2["motion::Axis (Z / pipette)"]
        prof["motion::TrapezoidProfile<br/>Q32.32 step generator"]
        link --> ctrl --> ax1 & ax2
        ax1 & ax2 --> prof
    end
    ax1 & ax2 --> hal["hal:: StepperDriver / DigitalInput / Encoder"]
    hal --> target["Target: GPIO + timer + QEI"]
    hal --> sim["Host: sim::SimMotor / switches<br/>(fault injection)"]
```

The firmware library (`firmware/`) compiles unchanged for the host and for
an ARM Cortex-M4F; CI builds both. Only `hal::` implementations differ.

## Class diagram

```mermaid
classDiagram
    class StepperDriver {
        <<interface>>
        +enable(bool)
        +set_direction(bool)
        +step()
    }
    class DigitalInput {
        <<interface>>
        +read() bool
    }
    class Encoder {
        <<interface>>
        +count() int32
        +zero()
    }
    class TrapezoidProfile {
        -v_, a_, frac_ : Q32.32
        +start(distance, limits) bool
        +tick() bool
        +abort()
        +stop_now()
    }
    class Axis {
        +home() CmdResult
        +move_to(target) CmdResult
        +emergency_stop()
        +reset()
        +tick()
        +following_error() int32
    }
    class CarouselController {
        -queue_ : RingBuffer~uint8,16~
        -events_ : RingBuffer~Event,32~
        +home() bool
        +enqueue_sample(slot) EnqueueResult
        +emergency_stop()
        +tick()
    }
    class HostLink {
        -rx_ : RingBuffer~uint8,256~
        -tx_ : RingBuffer~uint8,512~
        +rx_isr(byte)
        +poll()
        +pop_tx(byte) bool
    }
    Axis *-- TrapezoidProfile
    Axis o-- StepperDriver
    Axis o-- DigitalInput
    Axis o-- Encoder
    CarouselController o-- "2" Axis
    HostLink o-- CarouselController
```

## Axis state machine

```mermaid
stateDiagram-v2
    [*] --> Unhomed
    Unhomed --> Homing : home()
    Idle --> Homing : home()
    Homing --> Idle : switch found (2-pass)
    Homing --> Faulted : HomeNotFound / Stall
    Idle --> Moving : move_to()
    Moving --> Idle : profile complete
    Moving --> Faulted : Stall (|cmd - enc| > threshold)
    Unhomed --> Faulted : emergency_stop()
    Idle --> Faulted : emergency_stop()
    Moving --> Faulted : emergency_stop()
    Faulted --> Unhomed : reset()
```

Homing is two-pass: seek the switch at a fast speed, back off until it
releases, then approach again at creep speed and zero on that edge. The
slow second pass makes the zero position repeatable regardless of where the
axis started or how fast it hit the switch the first time. If the switch is
still active after backing off, it is reported as stuck rather than
trusted.

`reset()` always lands in `Unhomed`: after a stall or e-stop the commanded
position can't be trusted, so the axis must be re-homed before it can move.

## Controller state machine

```mermaid
stateDiagram-v2
    [*] --> Unhomed
    Unhomed --> HomingZ : home()
    HomingZ --> HomingCarousel : Z idle at top
    HomingCarousel --> Ready : index found
    Ready --> Rotating : slot queued
    Rotating --> Lowering : carousel at slot
    Lowering --> Dwelling : Z at depth
    Dwelling --> Raising : dwell elapsed
    Raising --> Rotating : next slot queued
    Raising --> Ready : queue empty
    Ready --> Faulted
    Rotating --> Faulted
    Lowering --> Faulted
    Dwelling --> Faulted
    Raising --> Faulted
    Faulted --> Unhomed : reset()
```

Any axis fault, interlock violation, or e-stop goes to `Faulted`. The
controller keeps the *first* fault as the root cause, halts every axis that
is still healthy, and flushes the sample queue.

## Safety interlock

The pipette must be at or above `z_safe_height` whenever the carousel
moves. It is enforced in two independent places:

1. **At command time.** `start_next_sample()` refuses to start a carousel
   move unless Z is idle and its commanded position is above the safe height.
2. **Continuously.** Every tick, if the carousel is busy and the Z
   *encoder* (not the commanded position) is below the safe height, the
   controller faults with `Interlock`.

Homing order follows the same rule: Z homes (raises) first, then the
carousel. The unit tests and `tools/analyze_run.py` also check the
interlock from outside the firmware, using the plant's true positions.

## Step generation (TrapezoidProfile)

* Runs at the control rate (10 kHz). Each tick it adds velocity to a Q32.32
  sub-step accumulator and emits a step when the accumulator crosses 1.0.
  This gives at most one step per tick, so `max_velocity < tick_hz` is
  enforced.
* The decel point is computed *online*: each tick it compares the remaining
  distance with the stopping distance `v * (v/a) / 2`. The same code handles
  triangular short moves, trapezoidal long moves, and mid-move `abort()`.
* Step count is exact by construction: the move ends when `steps_done ==
  target`, not when the velocity curve "should" end. A creep speed
  (`min_velocity`) covers the last few steps.
* Integer math only, so there's no FPU dependence in the ISR path and
  results are bit-identical on host and target.

## Stall detection

Each axis compares its commanded step count with the encoder every tick.
If `|following error|` exceeds `stall_threshold_steps` (8 by default), the
axis faults immediately. The simulator injects stalls in two ways: a
mechanical jam (the load stops after N steps) and pull-out (steps arriving
faster than the motor can follow under load are lost). Both are caught
within threshold + 1 lost steps.

## Serial protocol

| Dir | Cmd | Name | Payload |
|---|---|---|---|
| → | 0x01 | PING | |
| → | 0x02 | HOME | |
| → | 0x03 | RUN_SLOT | `slot:u8` |
| → | 0x04 | GET_STATUS | |
| → | 0x05 | ESTOP | |
| → | 0x06 | RESET | |
| ← | 0x80 | ACK | `cmd:u8` |
| ← | 0x81 | PONG | |
| ← | 0x84 | STATUS | ctrl state, ctrl fault, car state/fault, Z state/fault, queued, `car_pos:i32be`, `z_pos:i32be` |
| ← | 0x8F | NACK | `cmd:u8, code:u8` |
| ← | 0x90 | EVENT | `type:u8, slot:u8, fault:u8, duration_ticks:u32be` |

Frame format: `A5 | LEN | CMD | PAYLOAD | CRC16_hi | CRC16_lo`, where CRC is
CRC-16/CCITT-FALSE over LEN..PAYLOAD. The parser processes one byte at a
time (ISR-friendly) and resyncs after a bad length or CRC. On the TX side a
frame is queued whole or not at all, so the host never sees a partial
frame.

## Memory and real-time constraints

* No dynamic allocation anywhere in `firmware/`. All queues are fixed-size
  `RingBuffer<T, N>` (SPSC, lock-free, acquire/release atomics).
* Compiled with `-fno-exceptions -fno-rtti` on both host and target.
* All `tick()` paths are O(1): no loops proportional to move length and no
  blocking calls.
