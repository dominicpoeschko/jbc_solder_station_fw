# The host tests of the remote protocol (src/remote/): framing, the command handler and its ranges, the heater's tip
# guard (src/TipGuard.hpp), and the remote's model (tui/Model.hpp, host/Frames.hpp). They build from a lone checkout -
# aglio comes from the sibling checkout in kvasir_work when there is one, else from GitHub.
#
# * clang: cmake -S tests -B build/tests-clang -G Ninja -DCMAKE_CXX_COMPILER=clang++
# * gcc:   cmake -S tests -B build/tests-gcc -G Ninja -DCMAKE_CXX_COMPILER=g++
# * then:  cmake --build build/tests-<c> && ctest --test-dir build/tests-<c> --output-on-failure
cmake_minimum_required(VERSION 3.28)

project(jbc_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 26)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# No build type is CI's build (.github/workflows/ci.yml): Release with its asserts, -O3 without NDEBUG - the firmware
# keeps its assert()s too.
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE
        Release
        CACHE STRING "" FORCE)
    set(CMAKE_CXX_FLAGS_RELEASE
        -O3
        CACHE STRING "" FORCE)
endif()

include(FetchContent)
if(NOT DEFINED FETCHCONTENT_SOURCE_DIR_AGLIO AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/../../aglio/CMakeLists.txt)
    set(FETCHCONTENT_SOURCE_DIR_AGLIO ${CMAKE_CURRENT_SOURCE_DIR}/../../aglio)
endif()
# Without enchantum (enum names in aglio's printing, not needed here) one dependency less to fetch.
set(AGLIO_USE_ENCHANTUM
    OFF
    CACHE BOOL "" FORCE)
FetchContent_Declare(
    aglio
    GIT_REPOSITORY https://github.com/dominicpoeschko/aglio.git
    GIT_TAG master
    SYSTEM)
# remote/Protocol.hpp sends mp-units quantities: aglio's serializer for them, and mp-units (aglio fetches v2.5.0, or
# FETCHCONTENT_SOURCE_DIR_MP-UNITS - the justfile points it at the firmware tree's copy)
set(AGLIO_USE_MP_UNITS
    ON
    CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(aglio)

# The heater loop's tests take the SDK's Pid (kvasir/Control/Pid.hpp, header-only, the standard library only):
# KVASIR_ROOT, else the sibling checkout, else a shallow clone without its submodules (its CMake is not used).
if(NOT KVASIR_ROOT AND DEFINED ENV{KVASIR_ROOT})
    set(KVASIR_ROOT "$ENV{KVASIR_ROOT}")
endif()
if(NOT KVASIR_ROOT AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/../../Kvasir_SDK/src/kvasir/Control/Pid.hpp)
    set(KVASIR_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../../Kvasir_SDK)
endif()
if(NOT KVASIR_ROOT)
    FetchContent_Declare(
        kvasir_sdk
        GIT_REPOSITORY https://github.com/kvasir-io/Kvasir_SDK.git
        GIT_TAG master
        GIT_SHALLOW TRUE
        GIT_SUBMODULES "" SOURCE_SUBDIR no_cmake)
    FetchContent_MakeAvailable(kvasir_sdk)
    set(KVASIR_ROOT ${kvasir_sdk_SOURCE_DIR})
endif()

enable_testing()

# The firmware's language flags (no exceptions, no RTTI) and warning set: clang -Weverything with ASan/UBSan (-g: the
# reports name file and line), gcc -Wall -Wextra -Wconversion.
function(jbc_test name)
    add_executable(${name} ${name}.cpp)
    target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/../src)
    target_link_libraries(${name} PRIVATE aglio::aglio mp-units::systems)
    target_compile_options(${name} PRIVATE -fno-exceptions -fno-rtti)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        target_compile_options(
            ${name}
            PRIVATE -Weverything
                    -Wno-c++98-compat
                    -Wno-c++98-compat-pedantic
                    -Wno-c++20-compat
                    -Wno-pre-c2x-compat
                    -Wno-padded
                    -Wno-switch-default
                    -Wno-covered-switch-default
                    -Wno-unsafe-buffer-usage
                    -Wno-exit-time-destructors
                    -Wno-global-constructors
                    -Wno-unknown-warning-option
                    -Wno-nrvo
                    -Wno-lifetime-safety-intra-tu-suggestions
                    -Wno-lifetime-safety-intra-tu-constructor-suggestions
                    -fsanitize=address,undefined
                    -fno-sanitize-recover=all
                    -fno-omit-frame-pointer
                    -g)
        target_link_options(${name} PRIVATE -fsanitize=address,undefined)
    else()
        target_compile_options(${name} PRIVATE -Wall -Wextra -pedantic -Wconversion -Wsign-conversion)
    endif()
    add_test(NAME ${name} COMMAND ${name})
    set_tests_properties(${name} PROPERTIES ENVIRONMENT "UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1")
endfunction()

jbc_test(protocol_test)
# what the LED, the digits and the buzzer say in every state (src/Signals.hpp)
jbc_test(signals_test)
jbc_test(handler_test)
# the heater's tip guard (src/TipGuard.hpp) in a closed loop with a simulated tip: healthy heat-ups pass, dead, stuck
# and open sensors trip and the heater stays off
jbc_test(tip_guard_test)
target_include_directories(tip_guard_test SYSTEM PRIVATE ${KVASIR_ROOT}/src)
# the heater's control (src/Temperature.hpp's order, tests/HeaterLoop.hpp): a two-node cartridge heats up and holds
# without overshoot, a long ground plane passes the guard, the transformer sees no DC, broken sensors trip in bounded
# heat
jbc_test(heater_control_test)
target_include_directories(heater_control_test SYSTEM PRIVATE ${KVASIR_ROOT}/src)
# which cartridge a heater current means, and when it gets 48 V (src/Cartridge.hpp)
jbc_test(cartridge_test)
# The connectors' outputs (src/remote/Outputs.hpp) on a model of the board's thermocouple switch
jbc_test(channel_test)
# the fixed order of heat, holder sensing and reading (src/HeatFrame.hpp) at every duty
jbc_test(heat_frame_test)
# the look at the other connectors for a second tool (src/SecondTool.hpp), slot by slot; Er11 in a loop: tip_guard_test
jbc_test(second_tool_test)
# tweezers on channel 3 (src/Tweezers.hpp): two simulated arms, a shared joint, the mains half-waves, broken parts
jbc_test(tweezers_test)
target_include_directories(tweezers_test SYSTEM PRIVATE ${KVASIR_ROOT}/src)
# the ADC interrupt's integer tip arithmetic (src/TipReading.hpp) against the float it replaced, every input
jbc_test(tip_reading_test)
# jbc_tui's model and graphs (tui/Model.hpp, tui/Plot.hpp) and the host's frame reader (host/Frames.hpp): no RTXUI, no
# sockets.
jbc_test(tui_model_test)
# the tui's own flags, not the firmware's: host code with exceptions (tui/CMakeLists.txt) - mp-units' text output
# (unit_symbol, its inplace_vector) holds a throw gcc refuses under -fno-exceptions
target_compile_options(tui_model_test PRIVATE -fexceptions)
target_include_directories(tui_model_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../host
                                                  ${CMAKE_CURRENT_SOURCE_DIR}/../tui)
