// Copyright (c) 2026 NandoMadrid (BeskarCode). MIT License.
#include "serial_reader.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>

namespace bno08x_rvc
{

namespace
{
double now_s()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

SerialReader::SerialReader(std::string port, double reconnect_sec, OnBytes on_bytes, OnOpen on_open,
  OnLost on_lost)
: port_(std::move(port)), reconnect_sec_(reconnect_sec), on_bytes_(std::move(on_bytes)),
  on_open_(std::move(on_open)), on_lost_(std::move(on_lost)) {}

SerialReader::~SerialReader() {stop();}

void SerialReader::start()
{
  stop_ = false;
  thread_ = std::thread([this] {loop();});
}

void SerialReader::stop()
{
  stop_ = true;
  if (thread_.joinable()) {
    thread_.join();
  }
  close_port();
}

bool SerialReader::open_port()
{
  int fd = ::open(port_.c_str(), O_RDONLY | O_NOCTTY);
  if (fd < 0) {
    on_open_(false, std::strerror(errno));
    return false;
  }
  termios tio{};
  if (tcgetattr(fd, &tio) != 0) {
    std::string why = std::strerror(errno);
    ::close(fd);
    on_open_(false, why);
    return false;
  }
  cfmakeraw(&tio);
  cfsetispeed(&tio, B115200);
  cfsetospeed(&tio, B115200);
  tio.c_cflag |= CLOCAL | CREAD;
  tio.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS);
  // read() returns once a whole frame (19 bytes) is in, or 0.1 s after the last byte: one wake-up per
  // frame, not one per byte
  tio.c_cc[VMIN] = 19;
  tio.c_cc[VTIME] = 1;
  if (tcsetattr(fd, TCSANOW, &tio) != 0) {
    std::string why = std::strerror(errno);
    ::close(fd);
    on_open_(false, why);
    return false;
  }
  tcflush(fd, TCIFLUSH);
  fd_ = fd;
  on_open_(true, "");
  return true;
}

void SerialReader::close_port()
{
  int fd = fd_.exchange(-1);
  if (fd >= 0) {
    ::close(fd);
  }
}

void SerialReader::loop()
{
  double next_try = 0.0;
  uint8_t buf[512];
  while (!stop_) {
    int fd = fd_.load();
    if (fd < 0) {
      if (now_s() >= next_try && !open_port()) {
        next_try = now_s() + reconnect_sec_;
      }
      if (fd_.load() < 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
      continue;
    }
    pollfd p{fd, POLLIN, 0};
    int r = ::poll(&p, 1, 200);                     // 200 ms: stop() is never kept waiting long
    if (r == 0 || (r < 0 && errno == EINTR)) {
      continue;
    }
    if (r < 0 || (p.revents & (POLLERR | POLLHUP | POLLNVAL))) {
      close_port();
      on_lost_(r < 0 ? std::strerror(errno) : "the port closed");
      next_try = now_s() + reconnect_sec_;
      continue;
    }
    ssize_t n = ::read(fd, buf, sizeof(buf));
    if (n < 0 && errno == EINTR) {
      continue;
    }
    if (n <= 0) {
      close_port();
      on_lost_(n < 0 ? std::strerror(errno) : "the port closed");
      next_try = now_s() + reconnect_sec_;
      continue;
    }
    on_bytes_(buf, static_cast<size_t>(n));
  }
}

}  // namespace bno08x_rvc
