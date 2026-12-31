// Copyright (c) 2026 NandoMadrid (BeskarCode). MIT License.
// The BNO085's UART-RVC frames: 0xAA 0xAA, then 17 bytes little-endian:
// index, yaw, pitch, roll (hundredths of a degree), x y z acceleration (mg), 4 reserved, checksum.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace bno08x_rvc
{

constexpr double G_PER_MG = 9.80665 / 1000.0;   // m/s^2 per mg

struct Sample
{
  int index = 0;
  double yaw = 0.0, pitch = 0.0, roll = 0.0;    // degrees, -180..180
  std::array<double, 3> accel{0.0, 0.0, 0.0};   // m/s^2, x y z
};

/** Feed it whatever the serial port gives; it returns the whole, good frames. A frame only
    counts if its checksum agrees, so 0xAA 0xAA inside the data does not fool it. */
class RvcParser
{
public:
  std::vector<Sample> feed(const uint8_t * data, size_t n);
  int bad_frames() const {return bad_;}

private:
  std::vector<uint8_t> buf_;
  int bad_ = 0;
};

/** (x, y, z, w) from the chip's angles: Rz(yaw) * Rx(pitch) * Ry(roll). In RVC mode the chip calls pitch the
    turn about its x axis and roll the one about y, not the usual ROS names: with them the other way round
    the orientation does not agree with the acceleration of the same frame. */
std::array<double, 4> quaternion(double yaw_deg, double pitch_deg, double roll_deg);

/** Body turn rate (rad/s, x y z) that takes orientation a to b in dt seconds. */
std::array<double, 3> body_rate(const std::array<double, 4> & a, const std::array<double, 4> & b, double dt);

/** What a sensor at rest in orientation q (x y z w) measures because of gravity: m/s^2, x y z. */
std::array<double, 3> gravity(const std::array<double, 4> & q);

}  // namespace bno08x_rvc
