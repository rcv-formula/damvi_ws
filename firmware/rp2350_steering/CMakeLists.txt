cmake_minimum_required(VERSION 3.13)

# Path to the Pico SDK 2.x checkout (RP2350 support required).
if(NOT DEFINED PICO_SDK_PATH AND DEFINED ENV{PICO_SDK_PATH})
    set(PICO_SDK_PATH $ENV{PICO_SDK_PATH})
endif()
if(NOT DEFINED PICO_SDK_PATH)
    message(FATAL_ERROR "Set PICO_SDK_PATH to a Pico SDK >= 2.0.0 checkout")
endif()

include(${PICO_SDK_PATH}/external/pico_sdk_import.cmake)

# Application sources are C++17; the SDK/toolchain startup files are assembled by Pico SDK.
project(damvi_steering_rp2350 C CXX ASM)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

pico_sdk_init()

set(DAMVI_APP_SOURCES
    src/main.cpp
    src/protocol.cpp
    src/steering.cpp
)
add_executable(damvi_steering_rp2350 ${DAMVI_APP_SOURCES})

target_include_directories(damvi_steering_rp2350 PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/include
)

# Strict warnings for our application sources only (not third-party SDK sources).
set_source_files_properties(${DAMVI_APP_SOURCES} PROPERTIES
    COMPILE_OPTIONS "-Wall;-Wextra;-Wpedantic;-Werror=return-type"
)

target_compile_definitions(damvi_steering_rp2350 PRIVATE
    # Custom USB CDC identity: Raspberry Pi VID + project-specific PID so the
    # ROS node can auto-detect this actuator. USB ID 2e8a:2350.
    USBD_VID=0x2E8A
    USBD_PID=0x2350
    USBD_MANUFACTURER="RCV Formula"
    USBD_PRODUCT="Damvi Steering RP2350"
    PICO_STDIO_USB_CONNECTION_WITHOUT_DTR=1
)

target_link_libraries(damvi_steering_rp2350 PRIVATE
    pico_stdlib
    hardware_gpio
    hardware_pwm
    hardware_clocks
    pico_status_led
    pico_stdio_usb
)

pico_enable_stdio_usb(damvi_steering_rp2350 1)
pico_enable_stdio_uart(damvi_steering_rp2350 0)

# Produces .elf, .uf2 (drag-and-drop / picotool), .bin, .hex, map and disassembly.
pico_add_extra_outputs(damvi_steering_rp2350)

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    target_link_options(damvi_steering_rp2350 PRIVATE -Wl,--gc-sections)
endif()
