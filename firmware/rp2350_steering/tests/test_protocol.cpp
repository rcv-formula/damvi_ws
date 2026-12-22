// Host unit tests for the firmware C++ protocol parser/encoder.
// Build: g++ -std=c++17 -Wall -Wextra -Iinclude tests/test_protocol.cpp src/protocol.cpp -o test_protocol
#include "damvi_steering/protocol.hpp"

#include <array>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace damvi::protocol;

namespace {
int g_failures = 0;

#define CHECK(cond)                                                           \
    do {                                                                      \
        if (!(cond)) {                                                        \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
            ++g_failures;                                                     \
        }                                                                     \
    } while (false)

void testCrc() {
    const std::uint8_t text[] = "123456789";
    CHECK(crc16Ccitt(text, 9) == 0x29B1u);
    CHECK(crc16Ccitt(nullptr, 0) == 0xFFFFu);
}

void testEncodeDecode() {
    std::array<std::uint8_t, 128> wire{};
    const ConfigPayload cfg{50, 1000, 2000, 500, 0.15f, 0.85f, 0.5f};
    const std::size_t n = encode(kMsgSetConfig, 0x1234, &cfg, sizeof(cfg), wire);
    CHECK(n == kOverhead + kSetConfigPayloadSize);
    CHECK(wire[0] == 0xA5 && wire[1] == 0x5A && wire[2] == 1 && wire[3] == kMsgSetConfig);
    CHECK(wire[4] == 0x34 && wire[5] == 0x12 && wire[6] == 20 && wire[7] == 0);

    Parser parser;
    std::optional<Frame> frame;
    for (std::size_t i = 0; i < n; ++i) {
        frame = parser.feed(wire[i]);
        if (frame.has_value()) {
            CHECK(i == n - 1);
        }
    }
    CHECK(frame.has_value());
    CHECK(frame->type == kMsgSetConfig);
    CHECK(frame->seq == 0x1234u);
    CHECK(frame->length == sizeof(cfg));
    CHECK(std::memcmp(frame->payload.data(), &cfg, sizeof(cfg)) == 0);
    CHECK(parser.crcErrors() == 0 && parser.framingErrors() == 0);

    // Tiny / invalid output buffers are rejected.
    std::array<std::uint8_t, 9> tiny{};
    CHECK(encode(kMsgPing, 1, nullptr, 0, tiny) == 0);
    CHECK(encode(kMsgPing, 1, nullptr, kMaxPayload + 1, wire) == 0);
    CHECK(encode(kMsgPing, 1, nullptr, 1, wire) == 0);
    CHECK(encode(kMsgPing, 1, nullptr, 0, static_cast<std::uint8_t*>(nullptr), 0) == 0);
}

void testStreamNoiseAndBackToBack() {
    std::array<std::uint8_t, 256> wire{};
    std::size_t n = 0;
    const float steer = -0.25f;
    n += encode(kMsgSetSteer, 1, &steer, sizeof(steer), wire.data() + n, wire.size() - n);
    // Include noise/fake SOF markers before and between real frames.
    wire[n++] = 0xA5;
    wire[n++] = 0xA5;
    wire[n++] = 0x00;
    // Complete fake frame header with unsupported version: rejected as framing error.
    wire[n++] = 0xA5;
    wire[n++] = 0x5A;
    wire[n++] = 0x7F;
    wire[n++] = 0x00;
    wire[n++] = 0x00;
    wire[n++] = 0x00;
    wire[n++] = 0x00;
    wire[n++] = 0x00;
    n += encode(kMsgPing, 2, nullptr, 0, wire.data() + n, wire.size() - n);
    n += encode(kMsgSetSteer, 3, &steer, sizeof(steer), wire.data() + n, wire.size() - n);

    Parser parser;
    std::vector<Frame> frames;
    for (std::size_t i = 0; i < n; ++i) {
        if (auto f = parser.feed(wire[i])) {
            frames.push_back(*f);
        }
    }
    CHECK(frames.size() == 3);
    if (frames.size() == 3) {
        CHECK(frames[0].type == kMsgSetSteer && frames[0].seq == 1 && frames[0].length == 4);
        CHECK(frames[1].type == kMsgPing && frames[1].seq == 2 && frames[1].length == 0);
        CHECK(frames[2].type == kMsgSetSteer && frames[2].seq == 3);
    }
}

void testCorruption() {
    std::array<std::uint8_t, 64> wire{};
    const float steer = 0.75f;
    const std::size_t n = encode(kMsgSetSteer, 7, &steer, sizeof(steer), wire);

    Parser parser;
    std::array<std::uint8_t, 64> corrupted{};
    std::memcpy(corrupted.data(), wire.data(), n);
    corrupted[9] ^= 0x01;  // flip one payload bit
    for (std::size_t i = 0; i < n; ++i) {
        CHECK(!parser.feed(corrupted[i]).has_value());
    }
    CHECK(parser.crcErrors() == 1);

    // The next valid frame is accepted after the CRC error.
    std::optional<Frame> last;
    for (std::size_t i = 0; i < n; ++i) {
        last = parser.feed(wire[i]);
    }
    CHECK(last.has_value() && last->seq == 7);

    // Oversized length rejected as a framing error.
    const std::array<std::uint8_t, 8> bogus{0xA5, 0x5A, 0x01, 0x01, 0x00, 0x00, 65, 0x00};
    for (auto b : bogus) {
        CHECK(!parser.feed(b).has_value());
    }
    CHECK(parser.framingErrors() == 1);

    // Wrong protocol version rejected.
    const std::array<std::uint8_t, 8> bad_version{0xA5, 0x5A, 0x02, 0x01, 0x00, 0x00, 0x00, 0x00};
    for (auto b : bad_version) {
        CHECK(!parser.feed(b).has_value());
    }
    CHECK(parser.framingErrors() == 2);

    // Corrupt CRC bytes.
    std::array<std::uint8_t, 16> ping{};
    const std::size_t pn = encode(kMsgPing, 3, nullptr, 0, ping);
    ping[pn - 1] ^= 0xFF;
    for (std::size_t i = 0; i < pn; ++i) {
        CHECK(!parser.feed(ping[i]).has_value());
    }
    CHECK(parser.crcErrors() == 2);
    last.reset();
    for (auto b : ping) {
        last = parser.feed(b);
    }
    // Still corrupted (same buffer), so nothing. Then a fresh frame works.
    CHECK(!last.has_value());
    for (auto b : wire) {
        if (auto f = parser.feed(b)) {
            last = f;
        }
    }
    CHECK(last.has_value() && last->seq == 7);

    // A truncated frame followed by repeated valid frames recovers on next SOF.
    parser.reset();
    for (std::size_t i = 0; i < 4; ++i) {
        CHECK(!parser.feed(wire[i]).has_value());
    }
    std::size_t decoded = 0;
    for (int repeat = 0; repeat < 2; ++repeat) {
        for (std::size_t i = 0; i < n; ++i) {
            if (parser.feed(wire[i]).has_value()) {
                ++decoded;
            }
        }
    }
    CHECK(decoded >= 1);
}

void testPayloadLayout() {
    AckPayload ack{};
    ack.acked_type = 1;
    ack.status = Status::ErrConfig;
    ack.applied_pulse_us = 0x5678;
    ack.applied_position = 0.85f;
    ack.pwm_frequency_hz = 50;
    ack.flags = 0x1F;
    ack.reserved = 0;
    const auto* a = reinterpret_cast<const std::uint8_t*>(&ack);
    CHECK(sizeof(ack) == 12);
    CHECK(a[0] == 1 && a[1] == 3 && a[2] == 0x78 && a[3] == 0x56);
    float roundtrip = 0.0f;
    std::memcpy(&roundtrip, a + 4, 4);
    CHECK(roundtrip == 0.85f);
    CHECK(a[8] == 50 && a[9] == 0 && a[10] == 0x1F && a[11] == 0);

    TelemetryPayload tel{};
    tel.uptime_ms = 0x11223344u;
    tel.flags = 0x1F;
    tel.last_error = Status::ErrValue;
    tel.fw_version = 0x0100;
    tel.applied_pulse_us = 1500;
    tel.applied_position = 0.5f;
    tel.servo_min = 0.15f;
    tel.servo_max = 0.85f;
    tel.neutral_position = 0.5f;
    tel.pwm_frequency_hz = 50;
    tel.pulse_min_us = 1000;
    tel.pulse_max_us = 2000;
    tel.servo_timeout_ms = 500;
    tel.good_frames = 12345u;
    tel.crc_errors = 2u;
    const auto* t = reinterpret_cast<const std::uint8_t*>(&tel);
    CHECK(sizeof(tel) == 42);
    CHECK(t[0] == 0x44 && t[1] == 0x33 && t[2] == 0x22 && t[3] == 0x11);
    CHECK(t[4] == 0x1F && t[5] == 2);
    CHECK((t[6] | (t[7] << 8)) == 0x0100);
    CHECK((t[8] | (t[9] << 8)) == 1500);
    CHECK((t[34] | (t[35] << 8) | (t[36] << 16) | (static_cast<std::uint32_t>(t[37]) << 24)) == 12345u);
    CHECK((t[38] | (t[39] << 8) | (t[40] << 16) | (static_cast<std::uint32_t>(t[41]) << 24)) == 2u);
}
}  // namespace

int main() {
    testCrc();
    testEncodeDecode();
    testStreamNoiseAndBackToBack();
    testCorruption();
    testPayloadLayout();
    if (g_failures == 0) {
        std::printf("test_protocol (C++): all checks passed\n");
        return 0;
    }
    std::printf("test_protocol (C++): %d failure(s)\n", g_failures);
    return 1;
}
