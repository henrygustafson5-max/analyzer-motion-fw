# analyzer-motion-fw

[![CI](https://github.com/henrygustafson5-max/analyzer-motion-fw/actions/workflows/ci.yml/badge.svg)](https://github.com/henrygustafson5-max/analyzer-motion-fw/actions/workflows/ci.yml)

Embedded C++ motion-control firmware for the **sample-handling subsystem of
a bench-top diagnostic analyzer**: a 12-cup rotary sample carousel and a
vertical pipette (Z) axis, both stepper-driven with encoder feedback.

The firmware core is written to embedded constraints (no heap, no
exceptions, no RTTI, integer-only ISR path). It is cross-compiled for an
ARM Cortex-M4F in CI and tested on the host against a plant simulation with
fault injection.

![Nominal run: 8 samples](docs/img/nominal_motion.png)

## What it does

* **Trapezoidal step generation** in Q32.32 fixed point at a 10 kHz control
  rate. It lands on exact step counts, never exceeds velocity or
  acceleration limits, and supports a controlled mid-move abort.
* **Two-pass homing** against a home switch or index flag, with detection
  of a missing or stuck switch.
* **Stall detection** by comparing commanded position with the encoder.
  Jams and lost steps are caught within 9 steps.
* **Sample workflow state machine**: rotate carousel (shortest path) →
  lower pipette → dwell (aspirate) → raise. A sample queue is fed by the
  host.
* **Safety interlock**: the carousel cannot rotate unless the pipette is
  clear of the cups. This is checked at command time *and* continuously
  against encoder feedback.
* **Fault handling**: the root cause is latched, healthy axes are halted,
  the queue is flushed, and the system must be reset and re-homed.
* **Host serial protocol**: framed with CRC-16, parsed one byte at a time
  (ISR-safe), resyncs on corruption, and sends asynchronous event
  reporting.
* **Analysis tooling**: Python post-processing of telemetry (plots,
  cycle-time statistics, an independent interlock audit) that gates CI.

See [docs/architecture.md](docs/architecture.md) for UML class and state
diagrams and the design rationale.

## Layout

```
firmware/            target code -- compiles for host and Cortex-M4F
  hal/               hardware abstraction interfaces
  motion/            TrapezoidProfile, Axis
  app/               CarouselController, instrument config
  protocol/          framing, CRC-16, HostLink command dispatcher
  util/              lock-free SPSC RingBuffer
sim/                 plant models (motor, encoder, switches, fault injection)
                     + scenario runner acting as the host PC
tests/               unit + integration tests (dependency-free harness)
tools/analyze_run.py telemetry analysis and plots
cmake/               arm-none-eabi toolchain file
```

## Build and run

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure      # unit tests + 5 sim scenarios

# run a scenario and analyze it
./build/analyzer_sim --scenario nominal --slots 3,7,1,11 --out runs/nominal
pip install -r tools/requirements.txt
python3 tools/analyze_run.py runs/nominal

# sanitizers
cmake -S . -B build-asan -DSANITIZE=ON && cmake --build build-asan -j && ctest --test-dir build-asan

# ARM Cortex-M4F cross-compile (needs gcc-arm-none-eabi)
cmake -S . -B build-arm -DFW_ONLY=ON -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake
cmake --build build-arm && arm-none-eabi-size -t build-arm/libanalyzer_fw.a
```

## Simulation scenarios

| Scenario | Injected condition | Expected firmware behavior |
|---|---|---|
| `nominal` | none | home, run all queued slots, no lost steps |
| `estop` | host sends ESTOP after 2 samples | halt immediately, reset, re-home, resume remaining slots |
| `jam` | carousel load jams mid-move | `Stall` on carousel → controller `CAROUSEL_AXIS` fault, Z halted |
| `overspeed` | motor pull-out rate below move speed | lost steps detected as `Stall` |
| `no-home` | Z home switch dead | Z drives into its hard stop, which is detected as a stall; homing fails safely |

Each run writes `telemetry.csv` and `events.csv`. The analysis script adds
`motion.png`, `cycle_time.png`, and `summary.md`.

Nominal result: about 4.7 s mean cycle time per sample (about 760
samples/hour), 0 lost steps, 0 interlock violations. Z travel dominates the
cycle; the carousel moves take under 1 s.

## Testing

* **Unit tests:** profile step accuracy over distances from 1 to 123,457
  steps, velocity and acceleration bounds, triangular vs trapezoidal
  moves, abort distance, CRC check value, frame round-trip and corruption
  resync, ring-buffer wraparound.
* **Integration tests:** firmware axes and controller driven against the
  plant model. They cover homing from arbitrary positions, a broken or
  stuck switch, soft limits, stall on jam, shortest-path rotation, a full
  multi-sample run checked against the plant's *true* position, e-stop
  recovery, and root-cause fault reporting.
* **CI:** host build and tests, ASan and UBSan, a Cortex-M4F
  cross-compile with a size report, and all scenarios plus analysis with
  plots uploaded as artifacts.
