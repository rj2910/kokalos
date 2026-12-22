// SPDX-License-Identifier: Apache-2.0
#include "kokalos/stop_lease.hpp"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cstring>
#include <sstream>

namespace kokalos {

double MonotonicSeconds() {
  timespec ts{};
#if defined(__APPLE__)
  clock_gettime(CLOCK_UPTIME_RAW, &ts);  // mach_absolute_time, as Python's time.monotonic()
#else
  clock_gettime(CLOCK_MONOTONIC, &ts);
#endif
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

std::unique_ptr<StopLease> StopLease::Open(const std::string& path, std::string* error) {
  const int fd = ::open(path.c_str(), O_RDONLY);
  if (fd < 0) { *error = "stop lease " + path + ": " + std::strerror(errno); return nullptr; }
  struct stat st{};
  if (::fstat(fd, &st) != 0 || st.st_size < static_cast<off_t>(kSize)) {
    *error = "stop lease " + path + ": smaller than " + std::to_string(kSize) + " bytes";
    ::close(fd);
    return nullptr;
  }
  void* map = ::mmap(nullptr, kSize, PROT_READ, MAP_SHARED, fd, 0);
  if (map == MAP_FAILED) {
    *error = "stop lease " + path + ": mmap: " + std::strerror(errno);
    ::close(fd);
    return nullptr;
  }
  uint32_t header[2];
  std::memcpy(header, map, sizeof(header));
  if (header[0] != kMagic || header[1] != kVersion) {
    std::ostringstream e;
    e << "stop lease " << path << ": not a theseus stop lease (magic 0x" << std::hex << header[0] << std::dec
      << ", version " << header[1] << ")";
    *error = e.str();
    ::munmap(map, kSize);
    ::close(fd);
    return nullptr;
  }
  return std::unique_ptr<StopLease>(new StopLease(fd, map));
}

StopLease::~StopLease() {
  ::munmap(map_, kSize);
  ::close(fd_);
}

std::optional<StopLease::Stop> StopLease::ReadStop() const {
  const uint8_t* rec = map_ + kStopOffset;
  for (int attempt = 0; attempt < 100; ++attempt) {
    uint64_t s1, s2;
    std::memcpy(&s1, rec, 8);
    std::atomic_thread_fence(std::memory_order_acquire);
    double alive, seen;
    uint32_t allow, reason;
    std::memcpy(&alive, rec + 8, 8);
    std::memcpy(&seen, rec + 16, 8);
    std::memcpy(&allow, rec + 24, 4);
    std::memcpy(&reason, rec + 28, 4);
    std::atomic_thread_fence(std::memory_order_acquire);
    std::memcpy(&s2, rec, 8);
    if (s1 % 2 == 0 && s1 == s2) return Stop{alive, seen, allow != 0, reason};
  }
  return std::nullopt;
}

const char* StopLease::ReasonText(uint32_t reason) {
  switch (reason) {
    case 1: return "stop button";
    case 2: return "operator heartbeat lost";
    case 3: return "no operator heard yet";
    case 4: return "runtime lost";
    default: return "unknown reason";
  }
}

std::string StopLease::Verdict(double now_s, double max_age_s) const {
  const auto s = ReadStop();
  if (!s) return "stop lease: no consistent read";
  const double age = now_s - s->alive;
  if (age > max_age_s) {
    std::ostringstream e;
    e << "stop lease: stop process lost (" << static_cast<int>(age * 1000) << " ms)";
    return e.str();
  }
  if (!s->allow) return std::string("stop lease: ") + ReasonText(s->reason);
  return "";
}

}  // namespace kokalos
