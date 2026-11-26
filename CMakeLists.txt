cmake_minimum_required(VERSION 3.20)
project(analyzer_motion_fw LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# FW_ONLY: build just the firmware library (used for the ARM cross-compile).
option(FW_ONLY "Build only the firmware library" OFF)
option(SANITIZE "Build with AddressSanitizer + UndefinedBehaviorSanitizer" OFF)

set(WARN -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion -Werror)

if(SANITIZE)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all)
    add_link_options(-fsanitize=address,undefined)
endif()

# ---------------------------------------------------------------------------
# Firmware core: no heap, no exceptions, no RTTI -- same flags as on target.
# ---------------------------------------------------------------------------
add_library(analyzer_fw STATIC
    firmware/motion/trapezoid.cpp
    firmware/motion/axis.cpp
    firmware/app/carousel_controller.cpp
    firmware/protocol/frame.cpp
    firmware/protocol/host_link.cpp
)
target_include_directories(analyzer_fw PUBLIC firmware)
target_compile_options(analyzer_fw PRIVATE ${WARN} -fno-exceptions -fno-rtti)

if(FW_ONLY)
    return()
endif()

# ---------------------------------------------------------------------------
# Host-side simulation, tests
# ---------------------------------------------------------------------------
add_library(analyzer_plant STATIC sim/plant.cpp)
target_include_directories(analyzer_plant PUBLIC sim)
target_link_libraries(analyzer_plant PUBLIC analyzer_fw)
target_compile_options(analyzer_plant PRIVATE ${WARN})

add_executable(analyzer_sim sim/main.cpp)
target_link_libraries(analyzer_sim PRIVATE analyzer_plant)
target_compile_options(analyzer_sim PRIVATE -Wall -Wextra -Werror)

add_executable(unit_tests
    tests/test_main.cpp
    tests/test_trapezoid.cpp
    tests/test_protocol.cpp
    tests/test_axis_controller.cpp
)
target_link_libraries(unit_tests PRIVATE analyzer_plant)
target_compile_options(unit_tests PRIVATE -Wall -Wextra -Werror)

enable_testing()
add_test(NAME unit_tests COMMAND unit_tests)
foreach(scn nominal estop jam overspeed no-home)
    add_test(NAME sim_${scn} COMMAND analyzer_sim --scenario ${scn} --out ${CMAKE_BINARY_DIR}/runs/${scn})
endforeach()
