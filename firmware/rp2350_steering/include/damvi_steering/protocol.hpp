// damvi_steering_rp2350 - USB CDC binary protocol (host <-> RP2350), C++17.
//
// SPDX-License-Identifier: MIT
//
// Wire format (little endian):
//   SOF0 SOF1 | version(1) | type(1) | seq(2) | length(2) | payload(length) | crc16(2)
//   SOF: 0xA5 0x5A, version: 1, CRC-16/CCITT-FALSE over version..payload.
//
// This header is portable C++ (no Pico SDK or heap dependencies) so the exact
// same parser is exercised by host unit tests and by the RP2350 firmware.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace damvi::protocol {

inline constexpr std::uint8_t kSof0 = 0xA5u;
inline constexpr std::uint8_t kSof1 = 0x5Au;
inline constexpr std::uint8_t kVersion = 1u;
inline constexpr std::size_t kMaxPayload = 64u;
inline constexpr std::size_t kHeaderSize = 8u;  // SOF(2) + version..length(6)
inline constexpr std::size_t kOverhead = 10u;   // header + crc(2)
inline constexpr std::size_t kMaxFrame = kHeaderSize + kMaxPayload + 2u;

// Host -> device
inline constexpr std::uint8_t kMsgSetSteer = 0x01u;
inline constexpr std::uint8_t kMsgSetConfig = 0x02u;
inline constexpr std::uint8_t kMsgPing = 0x03u;

// Device -> host
inline constexpr std::uint8_t kMsgAck = 0x81u;
inline constexpr std::uint8_t kMsgTelemetry = 0x82u;

// ACK status / last_error codes
enum class Status : std::uint8_t {
    Ok = 0,
    ErrLength = 1,
    ErrValue = 2,
    ErrConfig = 3,
    ErrUnsupported = 4,
};

// Status flags
inline constexpr std::uint8_t kFlagOutputEnabled = 1u << 0;
inline constexpr std::uint8_t kFlagFailsafeActive = 1u << 1;
inline constexpr std::uint8_t kFlagSteerReceived = 1u << 2;
inline constexpr std::uint8_t kFlagUsbConnected = 1u << 3;
inline constexpr std::uint8_t kFlagStatusLedOn = 1u << 4;

inline constexpr std::uint16_t kFirmwareVersion = (1u << 8) | 0u;  // major << 8 | minor

inline constexpr std::size_t kSetSteerPayloadSize = 4u;
inline constexpr std::size_t kSetConfigPayloadSize = 20u;

// SET_CONFIG payload. Identical fields/names to the steering parameters of the
// ROS node and to VESC/damvi servo settings.
struct __attribute__((packed)) ConfigPayload {
    std::uint16_t pwm_frequency_hz;
    std::uint16_t pulse_min_us;
    std::uint16_t pulse_max_us;
    std::uint16_t servo_timeout_ms;
    float servo_min;
    float servo_max;
    float neutral_position;
};

struct __attribute__((packed)) AckPayload {
    std::uint8_t acked_type;
    Status status;
    std::uint16_t applied_pulse_us;
    float applied_position;
    std::uint16_t pwm_frequency_hz;
    std::uint8_t flags;
    std::uint8_t reserved;
};

struct __attribute__((packed)) TelemetryPayload {
    std::uint32_t uptime_ms;
    std::uint8_t flags;
    Status last_error;
    std::uint16_t fw_version;
    std::uint16_t applied_pulse_us;
    float applied_position;
    float servo_min;
    float servo_max;
    float neutral_position;
    std::uint16_t pwm_frequency_hz;
    std::uint16_t pulse_min_us;
    std::uint16_t pulse_max_us;
    std::uint16_t servo_timeout_ms;
    std::uint32_t good_frames;
    std::uint32_t crc_errors;
};

static_assert(sizeof(ConfigPayload) == kSetConfigPayloadSize, "config payload layout changed");
static_assert(sizeof(AckPayload) == 12u, "ACK payload layout changed");
static_assert(sizeof(TelemetryPayload) == 42u, "telemetry payload layout changed");

struct Frame {
    std::uint8_t type = 0;
    std::uint16_t seq = 0;
    std::uint16_t length = 0;
    std::array<std::uint8_t, kMaxPayload> payload{};
};

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR.
constexpr std::uint16_t crc16Update(std::uint16_t crc, std::uint8_t byte) noexcept {
    crc = static_cast<std::uint16_t>(crc ^ (static_cast<std::uint16_t>(byte) << 8));
    for (int bit = 0; bit < 8; ++bit) {
        crc = (crc & 0x8000u) != 0u ? static_cast<std::uint16_t>((crc << 1) ^ 0x1021u)
                                    : static_cast<std::uint16_t>(crc << 1);
    }
    return crc;
}

inline std::uint16_t crc16Ccitt(const std::uint8_t* data, std::size_t length,
                                std::uint16_t initial = 0xFFFFu) noexcept {
    std::uint16_t crc = initial;
    for (std::size_t i = 0; i < length; ++i) {
        crc = crc16Update(crc, data[i]);
    }
    return crc;
}

// Incremental stream parser. Corrupt/oversized/wrong-version frames are counted
// and dropped; the parser re-synchronises on the next SOF marker.
class Parser {
public:
    void reset() noexcept {
        state_ = State::WaitSof0;
        header_index_ = 0;
        payload_index_ = 0;
        payload_length_ = 0;
        crc_received_lo_ = 0;
        crc_calculated_ = 0;
        crc_errors_ = 0;
        framing_errors_ = 0;
        type_ = 0;
        seq_ = 0;
    }

    std::optional<Frame> feed(std::uint8_t byte) noexcept;

    std::uint32_t crcErrors() const noexcept { return crc_errors_; }
    std::uint32_t framingErrors() const noexcept { return framing_errors_; }

private:
    enum class State : std::uint8_t { WaitSof0, WaitSof1, Header, Payload, CrcLo, CrcHi };

    State state_ = State::WaitSof0;
    std::array<std::uint8_t, 6> header_{};
    std::size_t header_index_ = 0;
    std::size_t payload_index_ = 0;
    std::uint16_t payload_length_ = 0;
    std::uint16_t type_ = 0;
    std::uint16_t seq_ = 0;
    std::array<std::uint8_t, kMaxPayload> payload_{};
    std::uint16_t crc_received_lo_ = 0;
    std::uint16_t crc_calculated_ = 0;
    std::uint32_t crc_errors_ = 0;
    std::uint32_t framing_errors_ = 0;
};

// Returns bytes written to out, or 0 if the deterministic buffer is too small
// or the payload is invalid.
std::size_t encode(std::uint8_t type, std::uint16_t seq, const void* payload, std::uint16_t length,
                   std::uint8_t* out, std::size_t out_capacity) noexcept;

template <std::size_t N>
inline std::size_t encode(std::uint8_t type, std::uint16_t seq, const void* payload,
                          std::uint16_t length, std::array<std::uint8_t, N>& out) noexcept {
    return encode(type, seq, payload, length, out.data(), N);
}

}  // namespace damvi::protocol
