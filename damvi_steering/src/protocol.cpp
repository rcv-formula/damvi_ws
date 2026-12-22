// damvi_steering_rp2350 - USB CDC binary protocol implementation (portable C++17).
// SPDX-License-Identifier: MIT
#include "damvi_steering/protocol.hpp"

#include <cstring>

namespace damvi::protocol {

std::optional<Frame> Parser::feed(std::uint8_t byte) noexcept {
    switch (state_) {
    case State::WaitSof0:
        if (byte == kSof0) {
            state_ = State::WaitSof1;
        }
        return std::nullopt;

    case State::WaitSof1:
        if (byte == kSof1) {
            state_ = State::Header;
            header_index_ = 0;
        } else if (byte != kSof0) {
            state_ = State::WaitSof0;
        }
        return std::nullopt;

    case State::Header:
        header_[header_index_++] = byte;
        if (header_index_ < header_.size()) {
            return std::nullopt;
        }
        {
            const std::uint8_t version = header_[0];
            type_ = header_[1];
            seq_ = static_cast<std::uint16_t>(header_[2] | (static_cast<std::uint16_t>(header_[3]) << 8));
            payload_length_ =
                static_cast<std::uint16_t>(header_[4] | (static_cast<std::uint16_t>(header_[5]) << 8));
            if (version != kVersion || payload_length_ > kMaxPayload) {
                framing_errors_++;
                state_ = State::WaitSof0;
                return std::nullopt;
            }
            crc_calculated_ = crc16Ccitt(header_.data(), header_.size());
            payload_index_ = 0;
            state_ = payload_length_ == 0u ? State::CrcLo : State::Payload;
        }
        return std::nullopt;

    case State::Payload:
        payload_[payload_index_++] = byte;
        crc_calculated_ = crc16Update(crc_calculated_, byte);
        if (payload_index_ >= payload_length_) {
            state_ = State::CrcLo;
        }
        return std::nullopt;

    case State::CrcLo:
        crc_received_lo_ = byte;
        state_ = State::CrcHi;
        return std::nullopt;

    case State::CrcHi: {
        const std::uint16_t received =
            static_cast<std::uint16_t>(crc_received_lo_ | (static_cast<std::uint16_t>(byte) << 8));
        state_ = State::WaitSof0;
        if (received != crc_calculated_) {
            crc_errors_++;
            return std::nullopt;
        }
        Frame frame;
        frame.type = static_cast<std::uint8_t>(type_);
        frame.seq = seq_;
        frame.length = payload_length_;
        if (payload_length_ > 0u) {
            std::memcpy(frame.payload.data(), payload_.data(), payload_length_);
        }
        return frame;
    }
    }
    state_ = State::WaitSof0;
    return std::nullopt;
}

std::size_t encode(std::uint8_t type, std::uint16_t seq, const void* payload, std::uint16_t length,
                   std::uint8_t* out, std::size_t out_capacity) noexcept {
    if (out == nullptr || length > kMaxPayload || (payload == nullptr && length > 0u)) {
        return 0u;
    }
    const std::size_t total = kOverhead + static_cast<std::size_t>(length);
    if (out_capacity < total) {
        return 0u;
    }
    out[0] = kSof0;
    out[1] = kSof1;
    out[2] = kVersion;
    out[3] = type;
    out[4] = static_cast<std::uint8_t>(seq & 0xFFu);
    out[5] = static_cast<std::uint8_t>(seq >> 8);
    out[6] = static_cast<std::uint8_t>(length & 0xFFu);
    out[7] = static_cast<std::uint8_t>(length >> 8);
    if (length > 0u) {
        std::memcpy(&out[8], payload, length);
    }
    const std::uint16_t crc = crc16Ccitt(&out[2], static_cast<std::size_t>(length) + 6u);
    out[8 + length] = static_cast<std::uint8_t>(crc & 0xFFu);
    out[9 + length] = static_cast<std::uint8_t>(crc >> 8);
    return total;
}

}  // namespace damvi::protocol
