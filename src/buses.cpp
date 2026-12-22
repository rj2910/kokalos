// SPDX-License-Identifier: Apache-2.0
#include "kokalos/buses.hpp"

#include <cerrno>
#include <cstring>

#if defined(__linux__)
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace kokalos {

#if defined(__linux__)
namespace {

int PollMs(std::chrono::microseconds t) {
  if (t.count() <= 0) return 0;
  return static_cast<int>((t.count() + 999) / 1000);
}

class SocketCanBus final : public CanBus {
 public:
  SocketCanBus(int fd, std::string name) : fd_(fd), name_(std::move(name)) {}
  ~SocketCanBus() override { ::close(fd_); }

  bool Send(const CanFrame& f) override {
    can_frame raw{};
    raw.can_id = f.id & CAN_SFF_MASK;  // standard frames only (protocol 1.1.2)
    raw.can_dlc = f.dlc;
    std::memcpy(raw.data, f.data.data(), 8);
    return ::write(fd_, &raw, sizeof(raw)) == static_cast<ssize_t>(sizeof(raw));
  }

  bool Receive(CanFrame* f, std::chrono::microseconds timeout) override {
    pollfd p{fd_, POLLIN, 0};
    if (::poll(&p, 1, PollMs(timeout)) <= 0) return false;
    can_frame raw{};
    if (::read(fd_, &raw, sizeof(raw)) != static_cast<ssize_t>(sizeof(raw))) return false;
    if (raw.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) return false;
    f->id = raw.can_id & CAN_SFF_MASK;
    f->dlc = raw.can_dlc;
    std::memcpy(f->data.data(), raw.data, 8);
    return true;
  }

  std::string Name() const override { return name_; }

 private:
  int fd_;
  std::string name_;
};

class PosixSerial final : public SerialPort {
 public:
  PosixSerial(int fd, std::string name) : fd_(fd), name_(std::move(name)) {}
  ~PosixSerial() override { ::close(fd_); }

  bool Write(const uint8_t* d, size_t n) override {
    size_t done = 0;
    while (done < n) {
      const ssize_t w = ::write(fd_, d + done, n - done);
      if (w < 0) {
        if (errno == EINTR || errno == EAGAIN) continue;
        return false;
      }
      done += static_cast<size_t>(w);
    }
    return true;
  }

  size_t Read(uint8_t* d, size_t n, std::chrono::microseconds timeout) override {
    pollfd p{fd_, POLLIN, 0};
    if (::poll(&p, 1, PollMs(timeout)) <= 0) return 0;
    const ssize_t r = ::read(fd_, d, n);
    return r > 0 ? static_cast<size_t>(r) : 0;
  }

  void DiscardInput() override { ::tcflush(fd_, TCIFLUSH); }
  std::string Name() const override { return name_; }

 private:
  int fd_;
  std::string name_;
};

speed_t BaudConstant(uint32_t baud) {
  switch (baud) {
    case 1000000: return B1000000;
    case 500000: return B500000;
    case 115200: return B115200;
    case 57600: return B57600;
    case 38400: return B38400;
    default: return 0;
  }
}

}  // namespace

std::unique_ptr<CanBus> OpenSocketCan(const std::string& ifname, std::string* error) {
  const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd < 0) { *error = std::string("socket: ") + std::strerror(errno); return nullptr; }
  ifreq ifr{};
  std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
  if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
    *error = ifname + ": " + std::strerror(errno);
    ::close(fd);
    return nullptr;
  }
  sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    *error = ifname + " bind: " + std::strerror(errno);
    ::close(fd);
    return nullptr;
  }
  return std::make_unique<SocketCanBus>(fd, ifname);
}

std::unique_ptr<SerialPort> OpenSerial(const std::string& device, uint32_t baud, std::string* error) {
  const speed_t speed = BaudConstant(baud);
  if (speed == 0) { *error = "unsupported baud " + std::to_string(baud); return nullptr; }
  const int fd = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) { *error = device + ": " + std::strerror(errno); return nullptr; }
  termios tio{};
  if (::tcgetattr(fd, &tio) != 0) { *error = "tcgetattr failed"; ::close(fd); return nullptr; }
  ::cfmakeraw(&tio);
  tio.c_cflag |= CLOCAL | CREAD;
  tio.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS);  // 8N1, [M] "8 data bits, no parity, 1 stop bit"
  ::cfsetispeed(&tio, speed);
  ::cfsetospeed(&tio, speed);
  if (::tcsetattr(fd, TCSANOW, &tio) != 0) { *error = "tcsetattr failed"; ::close(fd); return nullptr; }
  return std::make_unique<PosixSerial>(fd, device);
}

#else  // not Linux: the core library and the mock still build and test.

std::unique_ptr<CanBus> OpenSocketCan(const std::string& ifname, std::string* error) {
  *error = "SocketCAN is Linux only (" + ifname + ")";
  return nullptr;
}

std::unique_ptr<SerialPort> OpenSerial(const std::string& device, uint32_t, std::string* error) {
  *error = "serial at 1 Mbit/s is implemented for Linux only (" + device + ")";
  return nullptr;
}

#endif

}  // namespace kokalos
