// DAMVI RP2350-Zero steering bridge (ROS 2 Jazzy, C++17).
// /commands/servo/position (std_msgs/Float64, normalized VESC servo position) -> USB CDC ASCII pulse
// commands. Signal loss disables the pulse output (OFF); it never commands a servo position.
#include "damvi_steering/steering_math.hpp"

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace {

using Float64 = std_msgs::msg::Float64;
using Clock = std::chrono::steady_clock;

constexpr int kBaudrate = 115200;
constexpr auto kUpdatePeriod = std::chrono::milliseconds(20);
constexpr auto kHandshakeTimeout = std::chrono::milliseconds(1000);
constexpr auto kRetryPeriod = std::chrono::milliseconds(1000);
constexpr auto kWriteTimeout = std::chrono::milliseconds(20);
constexpr char kBanner[] = "DAMVI_STEERING 1\n";

bool readHexId(const std::filesystem::path& file, unsigned& value) {
    std::error_code ec;
    const auto canonical = std::filesystem::canonical(file, ec);
    if (ec) {
        return false;
    }
    std::ifstream input(canonical);
    std::string token;
    if (!(input >> token)) {
        return false;
    }
    try {
        std::size_t used = 0;
        value = static_cast<unsigned>(std::stoul(token, &used, 16));
        return used == token.size();
    } catch (...) {
        return false;
    }
}

// Auto-discover exactly one DAMVI RP2350 CDC device (2e8a:2350) by sysfs VID/PID.
std::string findSteeringDevice() {
    namespace fs = std::filesystem;
    std::vector<std::string> found;
    for (int index = 0; index < 10; ++index) {
        const std::string name = "ttyACM" + std::to_string(index);
        const std::string dev = "/dev/" + name;
        std::error_code ec;
        if (::access(dev.c_str(), F_OK) != 0) {
            continue;
        }
        fs::path device = fs::canonical(fs::path("/sys/class/tty") / name / "device", ec);
        if (ec) {
            continue;
        }
        for (int depth = 0; depth < 4 && !device.empty(); ++depth) {
            unsigned vid = 0;
            unsigned pid = 0;
            if (readHexId(device / "idVendor", vid) && readHexId(device / "idProduct", pid)) {
                if (vid == 0x2E8A && pid == 0x2350) {
                    found.push_back(dev);
                }
                break;
            }
            const fs::path parent = device.parent_path();
            if (parent == device) {
                break;
            }
            device = parent;
        }
    }
    if (found.empty()) {
        throw std::runtime_error("No DAMVI RP2350 steering USB CDC port found (VID 2e8a PID 2350)");
    }
    if (found.size() > 1) {
        throw std::runtime_error("Multiple DAMVI RP2350 steering devices found; set serial_port explicitly");
    }
    return found.front();
}

// Minimal non-blocking POSIX serial port: raw 115200 8N1, bounded writes, non-blocking reads.
class SerialPort {
public:
    int fd = -1;
    int last_errno = 0;

    ~SerialPort() { close(); }

    bool open(const std::string& device) {
        close();
        fd = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) {
            last_errno = errno;
            return false;
        }
        termios tio{};
        if (::tcgetattr(fd, &tio) != 0) {
            return fail(errno);
        }
        ::cfmakeraw(&tio);
        tio.c_cflag |= static_cast<tcflag_t>(CLOCAL | CREAD);
#ifdef CRTSCTS
        tio.c_cflag &= static_cast<tcflag_t>(~CRTSCTS);
#endif
        tio.c_cc[VMIN] = 0;
        tio.c_cc[VTIME] = 0;
        ::cfsetispeed(&tio, B115200);
        ::cfsetospeed(&tio, B115200);
        if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
            return fail(errno);
        }
        ::tcflush(fd, TCIOFLUSH);
        return true;
    }

    void close() {
        if (fd >= 0) {
            ::close(fd);
            fd = -1;
        }
    }

    std::string error() const { return std::strerror(last_errno); }

    bool write(std::string_view data) {
        std::size_t offset = 0;
        const auto deadline = Clock::now() + kWriteTimeout;
        while (offset < data.size()) {
            const ssize_t written = ::write(fd, data.data() + offset, data.size() - offset);
            if (written > 0) {
                offset += static_cast<std::size_t>(written);
                continue;
            }
            if (written < 0 && errno == EINTR) {
                continue;
            }
            if (written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                const auto now = Clock::now();
                if (now >= deadline) {
                    last_errno = ETIMEDOUT;
                    return false;
                }
                const auto remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
                pollfd pfd{fd, POLLOUT, 0};
                if (::poll(&pfd, 1, static_cast<int>(std::min<long long>(remaining_ms, 20))) < 0 && errno != EINTR) {
                    last_errno = errno;
                    return false;
                }
                continue;
            }
            last_errno = written == 0 ? EPIPE : errno;
            return false;
        }
        return true;
    }

    bool readAvailable(std::string& reply) {
        char buffer[64];
        for (;;) {
            const ssize_t count = ::read(fd, buffer, sizeof(buffer));
            if (count > 0) {
                reply.append(buffer, static_cast<std::size_t>(count));
                continue;
            }
            if (count == 0 || errno == EAGAIN || errno == EWOULDBLOCK) {
                return true;
            }
            if (errno == EINTR) {
                continue;
            }
            last_errno = errno;
            return false;
        }
    }

private:
    bool fail(int error_number) {
        last_errno = error_number;
        close();
        return false;
    }
};

rcl_interfaces::msg::ParameterDescriptor readOnly(const char* description) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.read_only = true;
    return descriptor;
}

class SteeringNode : public rclcpp::Node {
public:
    SteeringNode() : rclcpp::Node("damvi_steering_node") {
        serial_port_ = declare_parameter<std::string>(
            "serial_port", "auto", readOnly("RP2350 USB CDC port, or auto for a single DAMVI RP2350"));
        servo_min_ = declare_parameter<double>("servo_min", damvi::steering::kDefaultServoMin,
                                              readOnly("Normalized steering lower limit (from vesc.yaml)"));
        servo_max_ = declare_parameter<double>("servo_max", damvi::steering::kDefaultServoMax,
                                              readOnly("Normalized steering upper limit (from vesc.yaml)"));
        pulse_min_us_ = declare_parameter<std::int64_t>("pulse_min_us", damvi::steering::kDefaultPulseMinUs,
                                                       readOnly("Servo pulse at normalized position 0"));
        pulse_max_us_ = declare_parameter<std::int64_t>("pulse_max_us", damvi::steering::kDefaultPulseMaxUs,
                                                       readOnly("Servo pulse at normalized position 1"));
        command_timeout_s_ = declare_parameter<double>("command_timeout_s", damvi::steering::kDefaultCommandTimeoutS,
                                                       readOnly("No valid steering message for this long -> output OFF"));

        if (serial_port_.empty()) {
            throw std::runtime_error("serial_port must identify the RP2350 USB CDC port");
        }
        if (!damvi::steering::validLimits(servo_min_, servo_max_, pulse_min_us_, pulse_max_us_)) {
            throw std::runtime_error("need 0 <= servo_min <= servo_max <= 1 and 500 <= pulse_min_us < pulse_max_us <= 2500");
        }
        if (!std::isfinite(command_timeout_s_) || command_timeout_s_ <= 0.0) {
            throw std::runtime_error("command_timeout_s must be finite and positive");
        }

        subscription_ = create_subscription<Float64>(
            "commands/servo/position", 1, std::bind(&SteeringNode::onCommand, this, std::placeholders::_1));
        timer_ = create_wall_timer(kUpdatePeriod, std::bind(&SteeringNode::update, this));
        RCLCPP_INFO(get_logger(), "damvi_steering_node started: servo=[%.2f, %.2f], pulse=[%ld, %ld] us, timeout=%.2f s, serial=%s",
                    servo_min_, servo_max_, static_cast<long>(pulse_min_us_), static_cast<long>(pulse_max_us_),
                    command_timeout_s_, serial_port_.c_str());
    }

    ~SteeringNode() override { closeLink(true); }

    void closeLink(bool send_off) {
        if (port_.fd >= 0) {
            if (send_off && !handshake_deadline_.has_value()) {
                (void)port_.write("OFF\n");
            }
            port_.close();
        }
        reply_.clear();
        handshake_deadline_.reset();
        command_.reset();
    }

private:
    struct Command {
        double position;
        Clock::time_point received_at;
    };

    void onCommand(const Float64::SharedPtr message) {
        if (std::isfinite(message->data)) {
            command_ = Command{message->data, Clock::now()};
        } else {
            command_.reset();  // invalid input immediately disables output on the next update
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Invalid servo position; output OFF");
        }
    }

    void fail(const std::string& reason, Clock::time_point now) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Steering USB %s: %s", serial_port_.c_str(), reason.c_str());
        closeLink(false);
        retry_at_ = now + kRetryPeriod;
    }

    void update() {
        const auto now = Clock::now();
        if (port_.fd < 0) {
            if (now < retry_at_) {
                return;
            }
            try {
                const std::string device = serial_port_ == "auto" ? findSteeringDevice() : serial_port_;
                if (!port_.open(device)) {
                    throw std::runtime_error("open " + device + ": " + port_.error());
                }
                reply_.clear();
                if (!port_.write("HELLO\n")) {
                    throw std::runtime_error("write HELLO: " + port_.error());
                }
                handshake_deadline_ = now + kHandshakeTimeout;
                connected_device_ = device;
            } catch (const std::exception& error) {
                fail(error.what(), now);
            }
            return;
        }

        if (handshake_deadline_.has_value()) {
            if (!port_.readAvailable(reply_)) {
                fail("read: " + port_.error(), now);
                return;
            }
            if (reply_.compare(0, sizeof(kBanner) - 1, kBanner) == 0) {
                handshake_deadline_.reset();
                command_.reset();
                RCLCPP_INFO(get_logger(), "Steering firmware connected on %s", connected_device_.c_str());
            } else if (now >= *handshake_deadline_ || reply_.size() >= 64) {
                fail("RP2350 steering firmware did not identify itself", now);
            }
            return;
        }

        if (!command_.has_value() ||
            std::chrono::duration<double>(now - command_->received_at).count() > command_timeout_s_) {
            if (!port_.write("OFF\n")) {
                fail("write OFF: " + port_.error(), now);
            }
            return;
        }

        const int pulse_us = damvi::steering::positionToPulseUs(command_->position, servo_min_, servo_max_,
                                                                 pulse_min_us_, pulse_max_us_);
        char frame[16];
        const int length = std::snprintf(frame, sizeof(frame), "P%04d\n", pulse_us);
        if (!port_.write(std::string_view(frame, static_cast<std::size_t>(length)))) {
            fail("write command: " + port_.error(), now);
        }
    }

    std::string serial_port_;
    std::string connected_device_;
    double servo_min_ = 0.0;
    double servo_max_ = 0.0;
    std::int64_t pulse_min_us_ = 0;
    std::int64_t pulse_max_us_ = 0;
    double command_timeout_s_ = 0.0;

    SerialPort port_;
    std::string reply_;
    std::optional<Clock::time_point> handshake_deadline_;
    Clock::time_point retry_at_{};
    std::optional<Command> command_;

    rclcpp::Subscription<Float64>::SharedPtr subscription_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<SteeringNode>();
        rclcpp::spin(node);
        node->closeLink(true);
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("damvi_steering_node"), "damvi_steering_node stopped: %s", error.what());
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
        return 1;
    }
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return 0;
}
