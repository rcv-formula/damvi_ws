cmake_minimum_required(VERSION 3.20)

# Waveshare RP2350-Zero. Servo frequency is fixed at build time; default 50 Hz (VESC compatible).
set(PICO_BOARD waveshare_rp2350_zero CACHE STRING "Pico SDK board")
set(SERVO_PWM_HZ 50 CACHE STRING "Servo PWM frequency in Hz")
if(NOT SERVO_PWM_HZ MATCHES "^[1-9][0-9]*$" OR SERVO_PWM_HZ LESS 25 OR SERVO_PWM_HZ GREATER 333)
    message(FATAL_ERROR "SERVO_PWM_HZ must be an integer between 25 and 333")
endif()

if(NOT DEFINED PICO_SDK_PATH AND DEFINED ENV{PICO_SDK_PATH})
    set(PICO_SDK_PATH $ENV{PICO_SDK_PATH})
endif()
if(NOT EXISTS "${PICO_SDK_PATH}/external/pico_sdk_import.cmake")
    message(FATAL_ERROR "Set PICO_SDK_PATH to a Pico SDK checkout")
endif()
include("${PICO_SDK_PATH}/external/pico_sdk_import.cmake")

project(damvi_steering_rp2350 C CXX ASM)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

pico_sdk_init()
if(NOT TARGET tinyusb_device)
    message(FATAL_ERROR "Initialize the Pico SDK lib/tinyusb submodule for USB CDC")
endif()

add_executable(damvi_steering_rp2350 src/main.cpp)
set_source_files_properties(src/main.cpp PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Wpedantic;-Werror=return-type")
target_link_libraries(damvi_steering_rp2350 PRIVATE
    pico_stdlib
    hardware_gpio
    hardware_pwm
    hardware_clocks
    hardware_watchdog
    pico_status_led
    pico_stdio_usb
)
target_compile_definitions(damvi_steering_rp2350 PRIVATE
    SERVO_PWM_HZ=${SERVO_PWM_HZ}
    # Project-specific USB CDC identity for auto-discovery: 2e8a:2350.
    USBD_VID=0x2E8A
    USBD_PID=0x2350
    USBD_MANUFACTURER="RCV Formula"
    USBD_PRODUCT="Damvi Steering RP2350"
    PICO_STDIO_USB_CONNECTION_WITHOUT_DTR=1
    PICO_STDIO_USB_CONNECT_WAIT_TIMEOUT_MS=0
    # Never let a non-reading USB host block the control loop for long.
    PICO_STDIO_USB_STDOUT_TIMEOUT_US=2000
)
pico_enable_stdio_usb(damvi_steering_rp2350 1)
pico_enable_stdio_uart(damvi_steering_rp2350 0)
pico_set_program_version(damvi_steering_rp2350 "1.1.0")
pico_add_extra_outputs(damvi_steering_rp2350)
