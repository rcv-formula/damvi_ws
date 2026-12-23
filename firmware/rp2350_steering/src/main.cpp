// DAMVI RP2350-Zero steering actuator: USB CDC ASCII -> servo PWM on GPIO15 (PCB marking 15).
// C++17, Pico SDK. No pulse is output before a valid command or after signal loss (OFF).
#include <cstdint>
#include <cstdio>
#include <string_view>

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/watchdog.h"
#include "pico/binary_info.h"
#include "pico/status_led.h"
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "pico/time.h"

#ifndef SERVO_PWM_HZ
#define SERVO_PWM_HZ 50
#endif

namespace {

constexpr std::uint32_t SERVO_GPIO = 15;
constexpr std::uint32_t PWM_TICK_HZ = 1000000;  // 1 MHz counter: one tick = one microsecond
constexpr std::uint32_t PWM_PERIOD_TICKS = (PWM_TICK_HZ + SERVO_PWM_HZ / 2) / SERVO_PWM_HZ;
constexpr std::uint16_t MIN_PULSE_US = 500;
constexpr std::uint16_t MAX_PULSE_US = 2500;
constexpr std::uint64_t COMMAND_TIMEOUT_US = 250000;
constexpr std::uint32_t LED_COLOR = PICO_COLORED_STATUS_LED_COLOR_FROM_RGB(0x00, 0x10, 0x00);

static_assert(PWM_PERIOD_TICKS > MAX_PULSE_US && PWM_PERIOD_TICKS <= 65536, "unsupported SERVO_PWM_HZ");

std::uint16_t g_pulse_us = 0;  // 0 means PWM output OFF (GPIO held low)
std::uint64_t g_last_command_us = 0;
bool g_identified = false;

void init_status_led() {
    if (status_led_init() && colored_status_led_supported()) {
        // Onboard WS2812 on GPIO16: dim green boot/run indicator, independent of USB state.
        (void)colored_status_led_set_on_with_color(LED_COLOR);
    }
}

void init_servo_pwm() {
    const std::uint32_t sys_hz = clock_get_hz(clk_sys);
    hard_assert(sys_hz % PWM_TICK_HZ == 0 && sys_hz / PWM_TICK_HZ < 256);
    const std::uint32_t slice = pwm_gpio_to_slice_num(SERVO_GPIO);
    pwm_config config = pwm_get_default_config();
    pwm_config_set_clkdiv_int(&config, static_cast<std::uint16_t>(sys_hz / PWM_TICK_HZ));
    pwm_config_set_wrap(&config, static_cast<std::uint16_t>(PWM_PERIOD_TICKS - 1));
    pwm_init(slice, &config, false);
    gpio_set_function(SERVO_GPIO, GPIO_FUNC_PWM);
    pwm_set_chan_level(slice, pwm_gpio_to_channel(SERVO_GPIO), 0);
    pwm_set_enabled(slice, true);
}

void set_pulse(std::uint16_t width_us) {
    // width_us == 0 disables the pulse train: the pin stays low instead of holding a servo position.
    pwm_set_gpio_level(SERVO_GPIO, width_us);
    g_pulse_us = width_us;
}

void reply(std::string_view text) {
    stdio_put_string(text.data(), static_cast<int>(text.size()), false, false);
}

void handle_line(std::string_view line) {
    if (line == "HELLO") {
        set_pulse(0);
        g_identified = true;
        reply("DAMVI_STEERING 1\n");
        return;
    }
    if (line == "STATUS") {
        char status[32];
        std::snprintf(status, sizeof(status), "PWM %u %u\n", static_cast<unsigned>(SERVO_PWM_HZ),
                      static_cast<unsigned>(g_pulse_us));
        reply(status);
        return;
    }
    if (line == "OFF") {
        set_pulse(0);
        return;
    }
    if (!g_identified || line.size() != 5 || line[0] != 'P') {
        return;
    }
    unsigned width_us = 0;
    for (std::size_t i = 1; i < line.size(); ++i) {
        if (line[i] < '0' || line[i] > '9') {
            return;
        }
        width_us = width_us * 10u + static_cast<unsigned>(line[i] - '0');
    }
    if (width_us >= MIN_PULSE_US && width_us <= MAX_PULSE_US) {
        g_last_command_us = time_us_64();
        set_pulse(static_cast<std::uint16_t>(width_us));
    }
}

}  // namespace

int main() {
    bi_decl(bi_1pin_with_name(SERVO_GPIO, "Steering servo PWM"));
    bi_decl(bi_1pin_with_name(PICO_DEFAULT_WS2812_PIN, "Run indicator WS2812"));

    init_status_led();
    init_servo_pwm();  // level 0: no pulses until a valid steering command arrives
    stdio_init_all();
    watchdog_enable(1000, true);

    char line[16];
    std::size_t length = 0;
    bool overflow = false;
    for (;;) {
        if (!stdio_usb_connected()) {
            if (g_pulse_us != 0) {
                set_pulse(0);
            }
            g_identified = false;
            length = 0;
            overflow = false;
        } else {
            if (g_pulse_us != 0 && time_us_64() - g_last_command_us >= COMMAND_TIMEOUT_US) {
                set_pulse(0);
            }
            // Bound RX work per iteration so heavy traffic cannot starve the timeout.
            for (unsigned i = 0; i < 32; ++i) {
                const int byte = getchar_timeout_us(0);
                if (byte < 0) {
                    break;
                }
                if (byte == '\n') {
                    if (!overflow) {
                        handle_line(std::string_view(line, length));
                    }
                    length = 0;
                    overflow = false;
                } else if (length == sizeof(line)) {
                    overflow = true;
                } else {
                    line[length++] = static_cast<char>(byte);
                }
            }
        }
        watchdog_update();
        sleep_ms(1);
    }
}
