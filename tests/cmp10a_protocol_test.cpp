// robot_image/hardware/sensors/cmp10a_imu_hardware's protocol.hpp (header-only; test_cmp10a_protocol.py builds
// and runs this with g++ and gtest) on bytes captured from the CMP10A (2026-11-27, still on a desk, 230400 baud, RSW
// 0x020E: acceleration, angular velocity, angle, quaternion at 200 Hz): two output sets.
#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "cmp10a_imu_hardware/protocol.hpp"

using cmp10a_imu_hardware::protocol::AxisMap;
using cmp10a_imu_hardware::protocol::Frame;
using cmp10a_imu_hardware::protocol::Parser;
namespace p = cmp10a_imu_hardware::protocol;

namespace
{
const char * kCapture =
  "5551020003000308ef09ae55520000000000000100a855537700dbffd50e08472b5559e17d0600e8ff2b173b"
  "5551030000000508ee09ad55520000000000000100a855537700dbffd50e08472b5559e17d0600e8ff2b173b";

std::vector<std::uint8_t> bytes(const std::string & hex)
{
  std::vector<std::uint8_t> out;
  for (std::size_t i = 0; i + 1 < hex.size(); i += 2) {
    out.push_back(static_cast<std::uint8_t>(std::stoi(hex.substr(i, 2), nullptr, 16)));
  }
  return out;
}

std::vector<Frame> parse(Parser & parser, const std::vector<std::uint8_t> & data, std::size_t chunk)
{
  std::vector<Frame> frames;
  for (std::size_t i = 0; i < data.size(); i += chunk) {
    const std::size_t n = std::min(chunk, data.size() - i);
    parser.feed(data.data() + i, n, [&](const Frame & f) {frames.push_back(f);});
  }
  return frames;
}

// v rotated by unit quaternion q (w x y z).
std::array<double, 3> rotate(const std::array<double, 4> & q, const std::array<double, 3> & v)
{
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  const double r[3][3] = {
    {1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
    {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
    {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}};
  return {r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
    r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2],
    r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2]};
}
}  // namespace

TEST(Parser, CapturedSets)
{
  Parser parser;
  const auto frames = parse(parser, bytes(kCapture), 4096);
  ASSERT_EQ(frames.size(), 8u);
  const std::uint8_t types[] = {0x51, 0x52, 0x53, 0x59};
  for (std::size_t i = 0; i < 8; ++i) {EXPECT_EQ(frames[i].type, types[i % 4]);}
  // acceleration (2, 3, 2051) LSB: flat, z = 1.0015 g; D3 is the temperature in 0.01 deg C
  EXPECT_EQ(frames[0].data[2], 2051);
  EXPECT_NEAR(frames[0].data[2] * p::kAccelScale, 9.8210, 1e-3);
  EXPECT_EQ(frames[0].data[3], 2543);
  // quaternion w = 0x7DE1 / 32768, yaw about 20.9 deg
  EXPECT_NEAR(frames[3].data[0] * p::kQuaternionScale, 0.98343, 1e-4);
  EXPECT_NEAR(frames[3].data[3] * p::kQuaternionScale, 0.18100, 1e-4);
  EXPECT_EQ(parser.checksum_errors(), 0u);
}

TEST(Parser, AnyChunking)
{
  for (std::size_t chunk : {1u, 3u, 10u, 11u, 12u, 50u}) {
    Parser parser;
    const auto frames = parse(parser, bytes(kCapture), chunk);
    EXPECT_EQ(frames.size(), 8u) << "chunk " << chunk;
  }
}

TEST(Parser, ResynchronizesAfterNoise)
{
  auto data = bytes(kCapture);
  data[11 + 5] ^= 0xFF;                                  // corrupt the first gyro packet
  data.insert(data.begin(), {0x00, 0x55, 0x12, 0x55});   // a tail, a 0x55 that isn't a header, a cut one
  Parser parser;
  const auto frames = parse(parser, data, 7);
  EXPECT_EQ(frames.size(), 7u);
  EXPECT_EQ(frames[0].type, 0x51);
  EXPECT_EQ(frames[1].type, 0x53);
  EXPECT_GE(parser.checksum_errors(), 1u);
}

TEST(Registers, Codes)
{
  EXPECT_EQ(p::last_type(0x020E), 0x59);   // acceleration, gyro, angle, quaternion
  EXPECT_EQ(p::last_type(0x001E), 0x54);   // factory: + magnetic field, no quaternion
  EXPECT_EQ(p::last_type(0), 0);
  EXPECT_DOUBLE_EQ(p::rate_hz(0x0B), 200.0);
  EXPECT_DOUBLE_EQ(p::rate_hz(0x06), 10.0);
  EXPECT_DOUBLE_EQ(p::rate_hz(0x0A), 0.0);
  const auto cmd = p::read_command(0x24);
  EXPECT_EQ(cmd[2], 0x27);
  EXPECT_EQ(cmd[3], 0x24);
}

TEST(AxisMap, Identity)
{
  const auto m = AxisMap::parse("x y z");
  const auto v = m.vector({1, 2, 3});
  EXPECT_EQ(v[0], 1);
  EXPECT_EQ(v[2], 3);
  const auto q = m.orientation({0.98343, 0.0, 0.0, 0.18100});
  EXPECT_NEAR(q[0], 0.98343 / std::hypot(0.98343, 0.181), 1e-9);
}

TEST(AxisMap, TurnedAboutZ)
{
  // Base x along the IMU's -y, base y along the IMU's x: the base is the IMU turned -90 deg about z.
  const auto m = AxisMap::parse("-y, x, z");
  const auto v = m.vector({1, 2, 3});
  EXPECT_EQ(v[0], -2);
  EXPECT_EQ(v[1], 1);
  EXPECT_EQ(v[2], 3);
  const auto q = m.orientation({1, 0, 0, 0});
  EXPECT_NEAR(q[0], std::sqrt(0.5), 1e-9);
  EXPECT_NEAR(q[3], -std::sqrt(0.5), 1e-9);
}

TEST(AxisMap, OrientationMatchesVectors)
{
  // For any IMU orientation, a base vector taken to the world through the base's orientation
  // lands where the same physical vector does through the IMU's.
  const std::array<double, 4> q_wi = {0.8, 0.2, -0.4, 0.4};   // normalized below
  const double n = std::sqrt(0.64 + 0.04 + 0.16 + 0.16);
  const std::array<double, 4> q = {q_wi[0] / n, q_wi[1] / n, q_wi[2] / n, q_wi[3] / n};
  for (const char * axes : {"x y z", "-y x z", "z x y", "x -y -z", "-z -y -x"}) {
    const auto m = AxisMap::parse(axes);
    const auto q_wb = m.orientation(q);
    const std::array<double, 3> v_i = {0.3, -1.2, 0.7};
    const auto via_base = rotate(q_wb, m.vector(v_i));
    const auto via_imu = rotate(q, v_i);
    for (int k = 0; k < 3; ++k) {EXPECT_NEAR(via_base[k], via_imu[k], 1e-9) << axes;}
  }
}

TEST(AxisMap, Rejects)
{
  EXPECT_THROW(AxisMap::parse("y x z"), std::invalid_argument);   // mirror
  EXPECT_THROW(AxisMap::parse("x x z"), std::invalid_argument);
  EXPECT_THROW(AxisMap::parse("x y"), std::invalid_argument);
  EXPECT_THROW(AxisMap::parse("x y w"), std::invalid_argument);
  EXPECT_THROW(AxisMap::parse("x y z x"), std::invalid_argument);
}
