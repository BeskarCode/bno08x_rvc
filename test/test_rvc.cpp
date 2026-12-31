// Copyright (c) 2026 NandoMadrid (BeskarCode). MIT License.
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "bno08x_rvc/rvc.hpp"

using bno08x_rvc::RvcParser;
using Bytes = std::vector<uint8_t>;

static Bytes frame(int index, int yaw, int pitch, int roll, int ax, int ay, int az)
{
  Bytes b{0xAA, 0xAA, static_cast<uint8_t>(index)};
  for (int v : {yaw, pitch, roll, ax, ay, az}) {
    b.push_back(v & 0xFF);
    b.push_back((v >> 8) & 0xFF);
  }
  b.insert(b.end(), 3, 0);
  unsigned sum = 0;
  for (size_t i = 2; i < b.size(); ++i) {sum += b[i];}
  b.push_back(sum & 0xFF);
  return b;
}

static std::vector<bno08x_rvc::Sample> feed(RvcParser & p, const Bytes & b) {return p.feed(b.data(), b.size());}

TEST(Rvc, DatasheetExample)
{
  // the example frame of the BNO08X datasheet: yaw 0.01, pitch -1.10, roll 20.85 degrees; -371, -20, 977 mg
  const Bytes b{0xAA, 0xAA, 0xDE, 0x01, 0x00, 0x92, 0xFF, 0x25, 0x08, 0x8D, 0xFE, 0xEC, 0xFF, 0xD1, 0x03, 0x00, 0x00,
    0x00, 0xE7};
  RvcParser p;
  auto s = feed(p, b);
  ASSERT_EQ(s.size(), 1u);
  EXPECT_EQ(s[0].index, 0xDE);
  EXPECT_NEAR(s[0].yaw, 0.01, 1e-9);
  EXPECT_NEAR(s[0].pitch, -1.10, 1e-9);
  EXPECT_NEAR(s[0].roll, 20.85, 1e-9);
  EXPECT_NEAR(s[0].accel[0], -371 * bno08x_rvc::G_PER_MG, 1e-9);
  EXPECT_NEAR(s[0].accel[1], -20 * bno08x_rvc::G_PER_MG, 1e-9);
  EXPECT_NEAR(s[0].accel[2], 977 * bno08x_rvc::G_PER_MG, 1e-9);
}

TEST(Rvc, ByteByByteAndNoiseBefore)
{
  Bytes b{0x00, 0x13, 0xAA};
  for (int i = 0; i < 3; ++i) {
    auto f = frame(i, -17999 + i, 4500, -300, 0, 0, 1000);
    b.insert(b.end(), f.begin(), f.end());
  }
  RvcParser p;
  size_t n = 0;
  for (uint8_t c : b) {n += p.feed(&c, 1).size();}
  EXPECT_EQ(n, 3u);
  EXPECT_EQ(p.bad_frames(), 0);
}

TEST(Rvc, WrongChecksumIsDroppedAndTheNextOneIsRead)
{
  auto bad = frame(1, 100, 0, 0, 0, 0, 1000), good = frame(2, 200, 0, 0, 0, 0, 1000);
  bad.back() ^= 0x55;
  bad.insert(bad.end(), good.begin(), good.end());
  RvcParser p;
  auto s = feed(p, bad);
  ASSERT_EQ(s.size(), 1u);
  EXPECT_EQ(s[0].index, 2);
  EXPECT_EQ(p.bad_frames(), 1);
}

TEST(Rvc, HeaderBytesInsideTheData)
{
  auto a = frame(0xAA, -21846, 0, 0, 0, 0, 0);     // index and yaw are all 0xAA
  auto b = frame(0xAB, 1, 2, 3, 4, 5, 6);
  a.insert(a.end(), b.begin(), b.end());
  RvcParser p;
  EXPECT_EQ(feed(p, a).size(), 2u);
}

TEST(Quaternion, OneAxisAtATime)
{
  const double h = std::sqrt(0.5);
  auto z = bno08x_rvc::quaternion(90, 0, 0), x = bno08x_rvc::quaternion(0, 90, 0), y = bno08x_rvc::quaternion(0, 0, 90);
  EXPECT_NEAR(z[2], h, 1e-12);
  EXPECT_NEAR(y[1], h, 1e-12);
  EXPECT_NEAR(x[0], h, 1e-12);
  EXPECT_NEAR(z[3], h, 1e-12);
}

TEST(BodyRate, EachAxisAndTheShortWayRound)
{
  using bno08x_rvc::body_rate;
  using bno08x_rvc::quaternion;
  const double deg = M_PI / 180;
  auto w = body_rate(quaternion(179.5, 0, 0), quaternion(-179.5, 0, 0), 0.01);
  EXPECT_NEAR(w[2], 100 * deg, 1e-9);
  w = body_rate(quaternion(0, 10, 0), quaternion(0, 9, 0), 0.01);
  EXPECT_NEAR(w[0], -100 * deg, 1e-9);
  w = body_rate(quaternion(0, 0, 10), quaternion(0, 0, 11), 0.01);
  EXPECT_NEAR(w[1], 100 * deg, 1e-9);
  // on its side (90 degrees about x), a turn about the world's vertical is about the body's y
  w = body_rate(quaternion(0, 90, 0), quaternion(1, 90, 0), 0.01);
  EXPECT_NEAR(w[1], 100 * deg, 1e-9);
  EXPECT_NEAR(w[2], 0, 1e-9);
  w = body_rate(quaternion(5, 5, 5), quaternion(5, 5, 5), 0.01);
  EXPECT_NEAR(w[0], 0, 1e-9);
  EXPECT_EQ(body_rate(quaternion(0, 0, 0), quaternion(9, 0, 0), 0.0)[2], 0.0);
}

TEST(Gravity, FlatAndTilted)
{
  using bno08x_rvc::gravity;
  using bno08x_rvc::quaternion;
  const double g = 9.80665;
  auto a = gravity(quaternion(77, 0, 0));          // flat, whatever the heading: all in z
  EXPECT_NEAR(a[0], 0, 1e-9);
  EXPECT_NEAR(a[1], 0, 1e-9);
  EXPECT_NEAR(a[2], g, 1e-9);
  EXPECT_NEAR(gravity(quaternion(0, 90, 0))[1], g, 1e-9);
  EXPECT_NEAR(gravity(quaternion(0, 0, 90))[0], -g, 1e-9);
}

// Which angle is about which axis, from frames of a sensor at rest: what gravity should give, and what it measured
TEST(Gravity, AgreesWithTheAccelerationOfTheSameFrame)
{
  using bno08x_rvc::gravity;
  using bno08x_rvc::quaternion;
  const double mg = bno08x_rvc::G_PER_MG;
  auto a = gravity(quaternion(0.01, -1.10, 20.85));        // the datasheet's example
  EXPECT_NEAR(a[0], -371 * mg, 0.5);
  EXPECT_NEAR(a[1], -20 * mg, 0.5);
  EXPECT_NEAR(a[2], 977 * mg, 0.5);
  a = gravity(quaternion(0.2, 3.1, -179.5));               // our BNO085, upside down
  EXPECT_NEAR(a[0], 0.09, 0.1);
  EXPECT_NEAR(a[1], 0.56, 0.1);
  EXPECT_NEAR(a[2], -9.81, 0.1);
}
