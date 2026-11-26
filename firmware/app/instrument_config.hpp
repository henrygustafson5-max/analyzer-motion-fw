// Mechanical / motion parameters for the reference instrument.
//
// Carousel: 1.8 deg stepper, 16x microstepping (3200 steps/motor rev),
//           3:1 belt reduction -> 9600 steps per carousel rev, 12 cups.
// Z axis:   2 mm-lead screw, 1.8 deg stepper at 4x microstepping
//           (800 steps/rev) -> 400 steps/mm; 40 mm travel, home switch at top.
#pragma once

#include "app/carousel_controller.hpp"
#include "motion/axis.hpp"

namespace fw::config {

constexpr std::uint32_t kTickHz = 10'000;  // control loop / step-generation rate

constexpr std::uint8_t kSlotCount = 12;
constexpr std::int32_t kStepsPerSlot = 800;
constexpr std::int32_t kCarouselStepsPerRev = kSlotCount * kStepsPerSlot;

constexpr std::int32_t kZStepsPerMm = 400;
constexpr std::int32_t kZTravel = 40 * kZStepsPerMm;
constexpr std::int32_t kZSafeHeight = 2 * kZStepsPerMm;      // probe clear of cup rims
constexpr std::int32_t kZSampleDepth = 35 * kZStepsPerMm;    // aspiration depth

inline motion::AxisConfig carousel_axis() {
    return motion::AxisConfig{
        "carousel",
        /*rotary=*/true,
        0, 0,
        /*move=*/{6000, 30000, 400},
        /*home_fast=*/{2400, 20000, 2400},
        /*home_slow=*/{300, 20000, 300},
        /*home_toward_negative=*/true,
        /*home_backoff_steps=*/200,
        /*home_max_travel_steps=*/kCarouselStepsPerRev + kCarouselStepsPerRev / 10,
        /*stall_threshold_steps=*/8,
    };
}

inline motion::AxisConfig z_axis() {
    return motion::AxisConfig{
        "z",
        /*rotary=*/false,
        0, kZTravel,
        /*move=*/{8000, 60000, 500},
        /*home_fast=*/{3000, 20000, 3000},
        /*home_slow=*/{300, 20000, 300},
        /*home_toward_negative=*/true,
        /*home_backoff_steps=*/400,
        /*home_max_travel_steps=*/kZTravel + kZTravel / 10,
        /*stall_threshold_steps=*/8,
    };
}

inline app::CarouselConfig carousel_controller() {
    return app::CarouselConfig{
        kTickHz,
        kSlotCount,
        kStepsPerSlot,
        kZSafeHeight,
        kZSampleDepth,
        /*dwell_ticks=*/kTickHz / 4,  // 250 ms aspiration
    };
}

}  // namespace fw::config
