// Non-blocking POSIX serial / TCP transport for the RP2350 steering actuator.
// SPDX-License-Identifier: MIT
#pragma once

#include "damvi_steering/protocol.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace damvi::transport {

inline constexpr std::uint16_t kUsbVid = 0x2E8A;  // Raspberry Pi
inline constexpr std::uint16_t kUsbPid = 0x2350;  // DAMVI steering RP2350 actuator
inline constexpr int kDefaultBaudrate = 115200;
inline constexpr double kDefaultWriteTimeoutS = 0.05;

// Thin reconnecting transport. An explicit port can be:
//   * a POSIX serial device path such as /dev/ttyACM0,
//   * "auto" to find our USB VID/PID (via /dev/serial/by-id or /sys), or
//   * "socket://host:port" for a TCP-attached bench / remote bridge.
class SerialLink {
public:
    SerialLink(std::string serial_port = "auto", int baudrate = kDefaultBaudrate,
               std::uint16_t usb_vid = kUsbVid, std::uint16_t usb_pid = kUsbPid,
               double write_timeout_s = kDefaultWriteTimeoutS);
    ~SerialLink();

    SerialLink(const SerialLink&) = delete;
    SerialLink& operator=(const SerialLink&) = delete;

    bool open();
    void close();
    bool connected() const noexcept { return fd_ >= 0; }

    // Queue one pre-encoded protocol frame. Returns false and closes on error.
    bool writeFrame(const std::uint8_t* data, std::size_t length);

    // Read all available bytes without blocking; returns CRC-valid decoded frames.
    std::vector<protocol::Frame> poll();

    const std::string& lastError() const noexcept { return last_error_; }
    const std::string& port() const noexcept { return port_; }
    protocol::Parser parser;

private:
    std::string resolvePort() const;
    std::string serial_port_;
    int baudrate_;
    std::uint16_t usb_vid_;
    std::uint16_t usb_pid_;
    double write_timeout_s_;
    std::string port_;
    std::string last_error_;
    int fd_ = -1;
    bool tcp_ = false;
};

}  // namespace damvi::transport
