// GoogleTest unit tests for the host side of the RP2350 wire protocol (pure C++17).
// SPDX-License-Identifier: MIT
#include "damvi_steering/protocol.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

using namespace damvi::protocol;

TEST(Protocol, CrcMatchesStandardVectorAndFirmware)
{
  const std::uint8_t text[] = "123456789";
  EXPECT_EQ(crc16Ccitt(text, 9), 0x29B1u);
  EXPECT_EQ(crc16Ccitt(nullptr, 0), 0xFFFFu);
  // Incremental update equals one-shot calculation.
  std::uint16_t crc = 0xFFFFu;
  for (std::uint8_t b : text) {
    if (b == 0) break;
    crc = crc16Update(crc, b);
  }
  EXPECT_EQ(crc, 0x29B1u);
}

TEST(Protocol, SetSteerFrameLayout)
{
  const float target = 0.5f;
  std::array<std::uint8_t, kMaxFrame> wire{};
  const std::size_t n = encode(kMsgSetSteer, 0x1234, &target, sizeof(target), wire);
  ASSERT_EQ(n, kOverhead + 4);
  EXPECT_EQ(wire[0], 0xA5);
  EXPECT_EQ(wire[1], 0x5A);
  EXPECT_EQ(wire[2], 1);
  EXPECT_EQ(wire[3], kMsgSetSteer);
  EXPECT_EQ(wire[4], 0x34);
  EXPECT_EQ(wire[5], 0x12);
  EXPECT_EQ(wire[6], 4);
  EXPECT_EQ(wire[7], 0);
  float decoded = 0.0f;
  std::memcpy(&decoded, wire.data() + 8, 4);
  EXPECT_EQ(decoded, 0.5f);
  const std::uint16_t expected_crc = crc16Ccitt(wire.data() + 2, 10);
  EXPECT_EQ(wire[12], static_cast<std::uint8_t>(expected_crc & 0xFF));
  EXPECT_EQ(wire[13], static_cast<std::uint8_t>(expected_crc >> 8));
}

TEST(Protocol, ConfigPayloadIs20BytesLittleEndian)
{
  ConfigPayload cfg{50, 1000, 2000, 500, 0.15f, 0.85f, 0.5f};
  std::array<std::uint8_t, kMaxFrame> wire{};
  const std::size_t n = encode(kMsgSetConfig, 7, &cfg, sizeof(cfg), wire);
  ASSERT_EQ(n, 10 + 20);
  const auto* p = wire.data() + 8;
  EXPECT_EQ(p[0], 50);
  EXPECT_EQ(p[1], 0);
  EXPECT_EQ(p[2], 0xE8);  // 1000 low
  EXPECT_EQ(p[3], 0x03);  // 1000 high
  EXPECT_EQ(p[4], 0xD0);  // 2000 low
  EXPECT_EQ(p[5], 0x07);  // 2000 high
  EXPECT_EQ(p[6], 0xF4);  // 500 low
  EXPECT_EQ(p[7], 0x01);  // 500 high
  float servo_min = 0.0f;
  std::memcpy(&servo_min, p + 8, 4);
  EXPECT_FLOAT_EQ(servo_min, 0.15f);

  ConfigPayload tuned{333, 600, 2400, 250, 0.2f, 0.8f, 0.45f};
  std::array<std::uint8_t, kMaxFrame> wire2{};
  ASSERT_EQ(encode(kMsgSetConfig, 8, &tuned, sizeof(tuned), wire2), 30);
  ConfigPayload decoded{};
  std::memcpy(&decoded, wire2.data() + 8, sizeof(decoded));
  EXPECT_EQ(decoded.pwm_frequency_hz, 333);
  EXPECT_EQ(decoded.pulse_min_us, 600);
  EXPECT_EQ(decoded.pulse_max_us, 2400);
  EXPECT_EQ(decoded.servo_timeout_ms, 250);
  EXPECT_FLOAT_EQ(decoded.servo_min, 0.2f);
  EXPECT_FLOAT_EQ(decoded.servo_max, 0.8f);
  EXPECT_FLOAT_EQ(decoded.neutral_position, 0.45f);
}

TEST(Protocol, PingRoundTripAndEncodeGuards)
{
  std::array<std::uint8_t, 32> wire{};
  const std::size_t n = encode(kMsgPing, 1, nullptr, 0, wire);
  ASSERT_EQ(n, kOverhead);
  EXPECT_EQ(wire[3], kMsgPing);
  EXPECT_EQ(wire[6], 0);
  EXPECT_EQ(wire[7], 0);
  Parser parser;
  std::optional<Frame> decoded;
  for (std::size_t i = 0; i < n; ++i) decoded = parser.feed(wire[i]);
  ASSERT_TRUE(decoded.has_value());
  EXPECT_EQ(decoded->type, kMsgPing);
  EXPECT_EQ(decoded->seq, 1);
  EXPECT_EQ(decoded->length, 0);

  std::array<std::uint8_t, kMaxFrame> big{};
  EXPECT_EQ(encode(kMsgPing, 1, nullptr, kMaxPayload + 1, big), 0u);
  EXPECT_EQ(encode(kMsgPing, 1, nullptr, 1, big), 0u);
  std::array<std::uint8_t, 9> tiny{};
  EXPECT_EQ(encode(kMsgPing, 1, nullptr, 0, tiny), 0u);
}

TEST(Protocol, StreamParserHandlesNoiseFragmentationAndBackToBackFrames)
{
  const float value = -0.25f;
  std::vector<std::uint8_t> stream = {0x00, 0xA5, 0xA5, 0x11, 0x22};
  std::array<std::uint8_t, kMaxFrame> tmp{};
  auto append = [&](std::uint8_t type, std::uint16_t seq, const void* payload, std::uint16_t length) {
    const std::size_t n = encode(type, seq, payload, length, tmp);
    stream.insert(stream.end(), tmp.begin(), tmp.begin() + static_cast<std::ptrdiff_t>(n));
  };
  append(kMsgSetSteer, 1, &value, 4);
  append(kMsgPing, 2, nullptr, 0);
  const ConfigPayload cfg{50, 1000, 2000, 500, 0.15f, 0.85f, 0.5f};
  append(kMsgSetConfig, 3, &cfg, sizeof(cfg));
  stream.insert(stream.end(), 40, 0);

  Parser parser;
  std::vector<Frame> frames;
  // One byte at a time: exactly what a fragmented USB CDC stream can deliver.
  for (std::uint8_t byte : stream) {
    if (auto f = parser.feed(byte)) frames.push_back(*f);
  }
  ASSERT_EQ(frames.size(), 3u);
  EXPECT_EQ(frames[0].type, kMsgSetSteer);
  EXPECT_EQ(frames[0].seq, 1);
  float decoded = 0.0f;
  std::memcpy(&decoded, frames[0].payload.data(), 4);
  EXPECT_FLOAT_EQ(decoded, -0.25f);
  EXPECT_EQ(frames[1].type, kMsgPing);
  EXPECT_EQ(frames[1].seq, 2);
  EXPECT_EQ(frames[1].length, 0);
  EXPECT_EQ(frames[2].type, kMsgSetConfig);
  EXPECT_EQ(frames[2].seq, 3);
  EXPECT_EQ(frames[2].length, 20);
  EXPECT_EQ(parser.crcErrors(), 0u);
  EXPECT_EQ(parser.framingErrors(), 0u);
}

TEST(Protocol, DropsCorruptFramesAndResynchronises)
{
  const float value = 0.75f;
  std::array<std::uint8_t, kMaxFrame> wire{};
  const std::size_t n = encode(kMsgSetSteer, 0x77, &value, 4, wire);
  auto corrupted = wire;
  corrupted[9] ^= 0x01;
  Parser parser;
  for (std::size_t i = 0; i < n; ++i) EXPECT_FALSE(parser.feed(corrupted[i]).has_value());
  EXPECT_EQ(parser.crcErrors(), 1u);
  std::optional<Frame> good;
  for (std::size_t i = 0; i < n; ++i) {
    if (auto f = parser.feed(wire[i])) good = f;
  }
  ASSERT_TRUE(good.has_value());
  EXPECT_EQ(good->seq, 0x77);

  std::array<std::uint8_t, kMaxFrame> ping{};
  const std::size_t pn = encode(kMsgPing, 3, nullptr, 0, ping);
  auto corrupt_crc = ping;
  corrupt_crc[pn - 1] ^= 0xFF;
  for (std::size_t i = 0; i < pn; ++i) EXPECT_FALSE(parser.feed(corrupt_crc[i]).has_value());
  EXPECT_EQ(parser.crcErrors(), 2u);
  std::optional<Frame> next;
  for (std::size_t i = 0; i < pn; ++i) {
    if (auto f = parser.feed(ping[i])) next = f;
  }
  ASSERT_TRUE(next.has_value());
  EXPECT_EQ(next->seq, 3);
}

TEST(Protocol, RejectsBadVersionAndOversizedLengthThenRecovers)
{
  Parser parser;
  const std::array<std::uint8_t, 8> bad_version{0xA5, 0x5A, 0x02, 0x01, 0x00, 0x00, 0x00, 0x00};
  for (auto b : bad_version) EXPECT_FALSE(parser.feed(b).has_value());
  EXPECT_EQ(parser.framingErrors(), 1u);
  const std::array<std::uint8_t, 8> oversized{0xA5, 0x5A, 0x01, 0x01, 0x00, 0x00, 65, 0x00};
  for (auto b : oversized) EXPECT_FALSE(parser.feed(b).has_value());
  EXPECT_EQ(parser.framingErrors(), 2u);
  std::array<std::uint8_t, 32> wire{};
  const std::size_t n = encode(kMsgPing, 9, nullptr, 0, wire);
  std::optional<Frame> decoded;
  for (std::size_t i = 0; i < n; ++i) {
    if (auto f = parser.feed(wire[i])) decoded = f;
  }
  ASSERT_TRUE(decoded.has_value());
  EXPECT_EQ(decoded->seq, 9);
}

TEST(Protocol, TruncatedFrameDoesNotWedgeParser)
{
  const float value = 0.75f;
  std::array<std::uint8_t, kMaxFrame> wire{};
  const std::size_t n = encode(kMsgSetSteer, 7, &value, 4, wire);
  Parser parser;
  for (std::size_t i = 0; i < 4; ++i) EXPECT_FALSE(parser.feed(wire[i]).has_value());
  std::size_t decoded = 0;
  for (int repeat = 0; repeat < 2; ++repeat) {
    for (std::size_t i = 0; i < n; ++i) {
      if (parser.feed(wire[i]).has_value()) ++decoded;
    }
  }
  EXPECT_GE(decoded, 1u);
}

TEST(Protocol, AckAndTelemetryDecodeLayout)
{
  AckPayload ack{};
  ack.acked_type = kMsgSetSteer;
  ack.status = Status::Ok;
  ack.applied_pulse_us = 1500;
  ack.applied_position = 0.85f;
  ack.pwm_frequency_hz = 50;
  ack.flags = kFlagOutputEnabled | kFlagFailsafeActive | kFlagSteerReceived;
  ack.reserved = 0;
  EXPECT_EQ(sizeof(ack), 12u);
  const auto* a = reinterpret_cast<const std::uint8_t*>(&ack);
  EXPECT_EQ(a[0], kMsgSetSteer);
  EXPECT_EQ(a[1], 0);
  EXPECT_EQ(a[2], 0xDC);  // 1500 = 0x05DC
  EXPECT_EQ(a[3], 0x05);
  float applied = 0.0f;
  std::memcpy(&applied, a + 4, 4);
  EXPECT_FLOAT_EQ(applied, 0.85f);
  EXPECT_EQ(a[8], 50);
  EXPECT_EQ(a[10], kFlagOutputEnabled | kFlagFailsafeActive | kFlagSteerReceived);

  TelemetryPayload tel{};
  tel.uptime_ms = 123456;
  tel.flags = kFlagOutputEnabled | kFlagSteerReceived | kFlagUsbConnected | kFlagStatusLedOn;
  tel.last_error = Status::Ok;
  tel.fw_version = kFirmwareVersion;
  tel.applied_pulse_us = 1240;
  tel.applied_position = 0.24f;
  tel.servo_min = 0.15f;
  tel.servo_max = 0.85f;
  tel.neutral_position = 0.50f;
  tel.pwm_frequency_hz = 50;
  tel.pulse_min_us = 1000;
  tel.pulse_max_us = 2000;
  tel.servo_timeout_ms = 500;
  tel.good_frames = 98765;
  tel.crc_errors = 3;
  EXPECT_EQ(sizeof(tel), 42u);
  const auto* t = reinterpret_cast<const std::uint8_t*>(&tel);
  EXPECT_EQ(t[0], 0x40);  // 123456 little endian 0x0001E240
  EXPECT_EQ(t[1], 0xE2);
  EXPECT_EQ(t[2], 0x01);
  EXPECT_EQ(t[3], 0x00);
  EXPECT_EQ(t[4], kFlagOutputEnabled | kFlagSteerReceived | kFlagUsbConnected | kFlagStatusLedOn);
  EXPECT_EQ(t[5], 0);
  EXPECT_EQ(t[6], 0x00);
  EXPECT_EQ(t[7], 0x01);
  EXPECT_EQ(t[8], 0xD8);  // 1240 = 0x04D8
  EXPECT_EQ(t[9], 0x04);
  std::uint32_t good = 0;
  std::uint32_t crc = 0;
  std::memcpy(&good, t + 34, 4);
  std::memcpy(&crc, t + 38, 4);
  EXPECT_EQ(good, 98765u);
  EXPECT_EQ(crc, 3u);
}
