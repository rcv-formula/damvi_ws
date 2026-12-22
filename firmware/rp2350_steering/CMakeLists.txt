cmake_minimum_required(VERSION 3.20)

set(PICO_BOARD waveshare_rp2350_zero CACHE STRING "Pico SDK board")
set(SERVO_PWM_HZ 50 CACHE STRING "Servo PWM frequency in Hz")
if(NOT SERVO_PWM_HZ MATCHES "^[1-9][0-9]*$" OR
   SERVO_PWM_HZ LESS 25 OR SERVO_PWM_HZ GREATER 333)
  message(FATAL_ERROR "SERVO_PWM_HZ must be an integer between 25 and 333")
endif()

if(NOT DEFINED PICO_SDK_PATH)
  set(PICO_SDK_PATH "$ENV{PICO_SDK_PATH}")
endif()
if(NOT EXISTS "${PICO_SDK_PATH}/external/pico_sdk_import.cmake")
  message(FATAL_ERROR "Set PICO_SDK_PATH to the Pico SDK checkout")
endif()
include("${PICO_SDK_PATH}/external/pico_sdk_import.cmake")

project(rp2350_steering C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()
if(NOT TARGET tinyusb_device)
  message(FATAL_ERROR "Initialize the Pico SDK lib/tinyusb submodule for USB CDC")
endif()

add_executable(rp2350_steering main.c)
set_target_properties(rp2350_steering PROPERTIES LINKER_LANGUAGE C)
target_link_libraries(rp2350_steering PRIVATE pico_stdlib hardware_pio hardware_pwm hardware_watchdog)
pico_generate_pio_header(rp2350_steering "${CMAKE_CURRENT_LIST_DIR}/boot_led.pio")
target_compile_definitions(rp2350_steering PRIVATE
  SERVO_PWM_HZ=${SERVO_PWM_HZ}
  PICO_STDIO_USB_CONNECT_WAIT_TIMEOUT_MS=0
  PICO_STDIO_USB_STDOUT_TIMEOUT_US=2000
)
pico_enable_stdio_usb(rp2350_steering 1)
pico_enable_stdio_uart(rp2350_steering 0)
pico_set_program_version(rp2350_steering "0.1.1")
pico_add_extra_outputs(rp2350_steering)
