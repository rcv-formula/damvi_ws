#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "hardware/clocks.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "hardware/watchdog.h"
#include "pico/binary_info.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"
#include "boot_led.pio.h"

enum {
    SERVO_GPIO = 15,
    PWM_TICK_HZ = 1000000,
    PWM_PERIOD_TICKS = (PWM_TICK_HZ + SERVO_PWM_HZ / 2) / SERVO_PWM_HZ,
    MIN_PULSE_US = 500,
    MAX_PULSE_US = 2500,
    COMMAND_TIMEOUT_US = 250000,
};

static uint16_t pulse_us;
static uint64_t last_command_us;
static bool identified;

static void light_boot_indicator(uint32_t sys_hz) {
    const uint pin = PICO_DEFAULT_WS2812_PIN;
    PIO pio;
    uint sm;
    uint offset;
    if (!pio_claim_free_sm_and_add_program_for_gpio_range(
            &boot_led_program, &pio, &sm, &offset, pin, 1, true)) {
        return;
    }

    pio_sm_config config = boot_led_program_get_default_config(offset);
    sm_config_set_set_pins(&config, pin, 1);
    sm_config_set_out_pins(&config, pin, 1);
    sm_config_set_out_shift(&config, false, false, 32);
    sm_config_set_clkdiv(&config, sys_hz / 10000000.0f);
    pio_sm_init(pio, sm, offset, &config);
    pio_sm_set_pins_with_mask(pio, sm, 0, 1u << pin);
    pio_sm_set_consecutive_pindirs(pio, sm, pin, 1, true);
    pio_gpio_init(pio, pin);
    pio_sm_set_enabled(pio, sm, true);

    sleep_us(300);
    // Send one dim green GRB word. The LED holds it and the PIO waits with the pin low.
    pio_sm_put(pio, sm, 0x10000000u);
}

static void set_pulse(uint16_t width_us) {
    pwm_set_gpio_level(SERVO_GPIO, width_us);
    pulse_us = width_us;
}

static void reply(const char *line) {
    stdio_put_string(line, (int)strlen(line), false, false);
}

static void handle_line(const char *line, size_t length) {
    if (length == 5 && memcmp(line, "HELLO", 5) == 0) {
        set_pulse(0);
        identified = true;
        reply("DAMVI_STEERING 1\n");
        return;
    }
    if (length == 6 && memcmp(line, "STATUS", 6) == 0) {
        char status[32];
        snprintf(status, sizeof(status), "PWM %u %u\n", SERVO_PWM_HZ, (unsigned)pulse_us);
        reply(status);
        return;
    }
    if (length == 3 && memcmp(line, "OFF", 3) == 0) {
        set_pulse(0);
        return;
    }
    if (!identified || length != 5 || line[0] != 'P') {
        return;
    }

    unsigned width_us = 0;
    for (size_t i = 1; i < length; ++i) {
        if (line[i] < '0' || line[i] > '9') {
            return;
        }
        width_us = 10 * width_us + (unsigned)(line[i] - '0');
    }
    if (MIN_PULSE_US <= width_us && width_us <= MAX_PULSE_US) {
        last_command_us = time_us_64();
        set_pulse((uint16_t)width_us);
    }
}

int main(void) {
    bi_decl(bi_1pin_with_name(SERVO_GPIO, "Steering servo PWM"));
    bi_decl(bi_1pin_with_name(PICO_DEFAULT_WS2812_PIN, "Boot indicator WS2812"));
    gpio_init(SERVO_GPIO);
    gpio_put(SERVO_GPIO, false);
    gpio_set_dir(SERVO_GPIO, GPIO_OUT);

    // A 1 MHz counter makes each compare tick one microsecond.
    uint32_t sys_hz = clock_get_hz(clk_sys);
    hard_assert(sys_hz % PWM_TICK_HZ == 0 && sys_hz / PWM_TICK_HZ < 256);
    uint slice = pwm_gpio_to_slice_num(SERVO_GPIO);
    pwm_config config = pwm_get_default_config();
    pwm_config_set_clkdiv_int(&config, sys_hz / PWM_TICK_HZ);
    pwm_config_set_wrap(&config, PWM_PERIOD_TICKS - 1);
    pwm_init(slice, &config, false);
    gpio_set_function(SERVO_GPIO, GPIO_FUNC_PWM);
    pwm_set_enabled(slice, true);

    light_boot_indicator(sys_hz);
    stdio_init_all();
    watchdog_enable(1000, true);

    char line[16];
    size_t length = 0;
    bool overflow = false;
    for (;;) {
        if (!stdio_usb_connected()) {
            if (pulse_us != 0) {
                set_pulse(0);
            }
            identified = false;
            length = 0;
            overflow = false;
        } else {
            if (pulse_us != 0 && time_us_64() - last_command_us >= COMMAND_TIMEOUT_US) {
                set_pulse(0);
            }
            // Limit the work per iteration so input traffic cannot starve the timeout.
            for (unsigned i = 0; i < 32; ++i) {
                int byte = getchar_timeout_us(0);
                if (byte < 0) {
                    break;
                }
                if (byte == '\n') {
                    if (!overflow) {
                        handle_line(line, length);
                    }
                    length = 0;
                    overflow = false;
                } else if (length == sizeof(line)) {
                    overflow = true;
                } else {
                    line[length++] = (char)byte;
                }
            }
        }
        watchdog_update();
        sleep_ms(1);
    }
}
