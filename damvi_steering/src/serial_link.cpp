// Non-blocking POSIX serial / TCP transport for the RP2350 steering actuator.
// SPDX-License-Identifier: MIT
#include "damvi_steering/serial_link.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

namespace damvi::transport {
namespace {

using Clock = std::chrono::steady_clock;

speed_t toSpeed(int baud) {
    switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
#ifdef B460800
    case 460800: return B460800;
#endif
#ifdef B921600
    case 921600: return B921600;
#endif
    default: return 0;
    }
}

std::string lowerAscii(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

bool readHexId(const std::filesystem::path& file, unsigned& value) {
    std::error_code ec;
    const auto canonical = std::filesystem::canonical(file, ec);
    if (ec) {
        return false;
    }
    std::ifstream in(canonical);
    std::string token;
    if (!(in >> token)) {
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

}  // namespace

SerialLink::SerialLink(std::string serial_port, int baudrate, std::uint16_t usb_vid, std::uint16_t usb_pid,
                       double write_timeout_s)
    : serial_port_(std::move(serial_port)),
      baudrate_(baudrate),
      usb_vid_(usb_vid),
      usb_pid_(usb_pid),
      write_timeout_s_(write_timeout_s) {}

SerialLink::~SerialLink() { close(); }

std::string SerialLink::resolvePort() const {
    const std::string configured = lowerAscii(serial_port_);
    if (!configured.empty() && configured != "auto") {
        return serial_port_;
    }

    namespace fs = std::filesystem;
    std::error_code ec;
    // Linux udev creates stable by-id names from our custom USB product string.
    const fs::path by_id_dir("/dev/serial/by-id");
    std::vector<std::string> candidates;
    if (fs::is_directory(by_id_dir, ec)) {
        for (const auto& entry : fs::directory_iterator(by_id_dir, ec)) {
            if (ec) {
                break;
            }
            const std::string name = entry.path().filename().string();
            const std::string lower = lowerAscii(name);
            if (lower.find("damvi_steering_rp2350") != std::string::npos ||
                (lower.find("damvi") != std::string::npos && lower.find("steering") != std::string::npos)) {
                candidates.push_back(entry.path().string());
            }
        }
    }
    if (!candidates.empty()) {
        std::sort(candidates.begin(), candidates.end());
        return candidates.front();
    }

    // Fallback without udev by-id links: inspect sysfs VID/PID of ttyACM devices.
    for (int index = 0; index < 10; ++index) {
        const std::string name = "ttyACM" + std::to_string(index);
        const std::string dev = "/dev/" + name;
        if (::access(dev.c_str(), F_OK) != 0) {
            continue;
        }
        fs::path node("/sys/class/tty");
        node /= name;
        node /= "device";
        fs::path device = fs::canonical(node, ec);
        if (ec) {
            continue;
        }
        unsigned vid = 0;
        unsigned pid = 0;
        for (int depth = 0; depth < 4 && !device.empty(); ++depth) {
            unsigned candidate_vid = 0;
            unsigned candidate_pid = 0;
            if (readHexId(device / "idVendor", candidate_vid) && readHexId(device / "idProduct", candidate_pid)) {
                vid = candidate_vid;
                pid = candidate_pid;
                break;
            }
            const fs::path parent = device.parent_path();
            if (parent == device) {
                break;
            }
            device = parent;
        }
        if (vid == usb_vid_ && pid == usb_pid_) {
            return dev;
        }
    }
    return {};
}

bool SerialLink::open() {
    close();
    last_error_.clear();
    port_ = resolvePort();
    if (port_.empty()) {
        last_error_ = "no USB device with VID 0x2e8a / PID 0x2350 found";
        return false;
    }

    const bool is_socket = port_.rfind("socket://", 0) == 0 || port_.rfind("tcp://", 0) == 0;
    if (is_socket) {
        const std::size_t scheme_end = port_.find("://") + 3;
        const std::string rest = port_.substr(scheme_end);
        const std::size_t colon = rest.rfind(':');
        if (colon == std::string::npos || colon == 0 || colon + 1 >= rest.size()) {
            last_error_ = "invalid TCP serial URL (expected socket://host:port)";
            return false;
        }
        const std::string host = rest.substr(0, colon);
        const std::string service = rest.substr(colon + 1);
        addrinfo hints{};
        hints.ai_family = AF_UNSPEC;
        hints.ai_socktype = SOCK_STREAM;
        addrinfo* results = nullptr;
        const int gai = ::getaddrinfo(host.c_str(), service.c_str(), &hints, &results);
        if (gai != 0) {
            last_error_ = std::string("getaddrinfo: ") + ::gai_strerror(gai);
            return false;
        }
        int last_errno = 0;
        for (addrinfo* ai = results; ai != nullptr; ai = ai->ai_next) {
            const int fd = ::socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
            if (fd < 0) {
                last_errno = errno;
                continue;
            }
            if (::connect(fd, ai->ai_addr, ai->ai_addrlen) == 0) {
                int one = 1;
                (void)::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
                fd_ = fd;
                tcp_ = true;
                parser.reset();
                break;
            }
            last_errno = errno;
            ::close(fd);
        }
        ::freeaddrinfo(results);
        if (fd_ < 0) {
            last_error_ = std::string("connect ") + port_ + ": " + std::strerror(last_errno);
            return false;
        }
        return true;
    }

    const speed_t speed = toSpeed(baudrate_);
    if (speed == 0) {
        last_error_ = "unsupported serial baudrate " + std::to_string(baudrate_);
        return false;
    }
    const int fd = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        last_error_ = "open " + port_ + ": " + std::strerror(errno);
        return false;
    }
    termios tio{};
    if (::tcgetattr(fd, &tio) != 0) {
        last_error_ = "tcgetattr " + port_ + ": " + std::strerror(errno);
        ::close(fd);
        return false;
    }
    ::cfmakeraw(&tio);
    tio.c_cflag |= static_cast<tcflag_t>(CLOCAL | CREAD);
    tio.c_cflag &= static_cast<tcflag_t>(~CRTSCTS);
    tio.c_iflag &= static_cast<tcflag_t>(~(IXON | IXOFF | IXANY));
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    ::cfsetispeed(&tio, speed);
    ::cfsetospeed(&tio, speed);
    if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
        last_error_ = "tcsetattr " + port_ + ": " + std::strerror(errno);
        ::close(fd);
        return false;
    }
    ::tcflush(fd, TCIOFLUSH);
    fd_ = fd;
    tcp_ = false;
    parser.reset();
    return true;
}

void SerialLink::close() {
    if (fd_ >= 0) {
        if (tcp_) {
            ::shutdown(fd_, SHUT_RDWR);
        }
        ::close(fd_);
        fd_ = -1;
    }
    tcp_ = false;
}

bool SerialLink::writeFrame(const std::uint8_t* data, std::size_t length) {
    if (fd_ < 0) {
        return false;
    }
    if (data == nullptr || length == 0) {
        return true;
    }
    std::size_t offset = 0;
    const auto deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(write_timeout_s_));
    while (offset < length) {
        ssize_t written = 0;
        if (tcp_) {
            written = ::send(fd_, data + offset, length - offset, MSG_NOSIGNAL | MSG_DONTWAIT);
        } else {
            written = ::write(fd_, data + offset, length - offset);
        }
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
                last_error_ = "serial write timeout";
                close();
                return false;
            }
            const auto remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
            pollfd pfd{fd_, POLLOUT, 0};
            const int ready = ::poll(&pfd, 1, static_cast<int>(std::min<long long>(remaining_ms, 50)));
            if (ready < 0 && errno != EINTR) {
                last_error_ = std::string("poll(POLLOUT): ") + std::strerror(errno);
                close();
                return false;
            }
            continue;
        }
        last_error_ = written == 0 ? "serial connection closed" : std::string("serial write: ") + std::strerror(errno);
        close();
        return false;
    }
    return true;
}

std::vector<protocol::Frame> SerialLink::poll() {
    std::vector<protocol::Frame> frames;
    if (fd_ < 0) {
        return frames;
    }
    std::uint8_t buffer[512];
    for (int round = 0; round < 64; ++round) {
        const ssize_t count = tcp_ ? ::recv(fd_, buffer, sizeof(buffer), MSG_DONTWAIT) : ::read(fd_, buffer, sizeof(buffer));
        if (count > 0) {
            for (ssize_t i = 0; i < count; ++i) {
                if (auto frame = parser.feed(buffer[i])) {
                    frames.push_back(*frame);
                }
            }
            continue;
        }
        if (count == 0) {
            if (tcp_) {
                last_error_ = "TCP connection closed by peer";
                close();
            }
            break;
        }
        if (errno == EINTR) {
            continue;
        }
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            break;
        }
        last_error_ = std::string("serial read: ") + std::strerror(errno);
        close();
        break;
    }
    return frames;
}

}  // namespace damvi::transport
