// Copyright (c) 2026 NandoMadrid (BeskarCode). MIT License.
// The sensor's serial port, read in its own thread: it waits with poll() for bytes (no waking up
// every 10 ms to look), takes a frame's worth at a time, and opens the port again when it is lost.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>

namespace bno08x_rvc
{

class SerialReader
{
public:
  using OnBytes = std::function<void(const uint8_t *, size_t)>;
  using OnOpen = std::function<void(bool ok, const std::string & why)>;   // why: the error when not ok
  using OnLost = std::function<void(const std::string & why)>;

  SerialReader(std::string port, double reconnect_sec, OnBytes on_bytes, OnOpen on_open, OnLost on_lost);
  ~SerialReader();
  void start();
  void stop();
  bool connected() const {return fd_.load() >= 0;}

private:
  void loop();
  bool open_port();
  void close_port();

  std::string port_;
  double reconnect_sec_;
  OnBytes on_bytes_;
  OnOpen on_open_;
  OnLost on_lost_;
  std::atomic<int> fd_{-1};
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

}  // namespace bno08x_rvc
