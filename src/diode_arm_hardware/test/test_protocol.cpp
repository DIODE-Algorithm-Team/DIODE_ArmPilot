#include <gtest/gtest.h>
#include "diode_arm_hardware/protocol.hpp"
using namespace diode_arm_hardware::wire;
TEST(Protocol, CrcAndFloat)
{
  const std::string input = "123456789";
  EXPECT_EQ(crc32(reinterpret_cast<const uint8_t *>(input.data()), input.size()), 0xcbf43926U);
  std::vector<uint8_t> data; putFloat(data, -1.25f); EXPECT_FLOAT_EQ(f32(data.data()), -1.25f);
}
TEST(Protocol, FragmentNoiseCorruptionAndConcatenation)
{
  Parser parser; auto bytes = encode({COMMAND, 123, 42, {1, 2, 3, 4}});
  auto corrupt = bytes; corrupt.back() ^= 1;
  const uint8_t noise[] = {0, 0xa5, 0, 0xff};
  EXPECT_TRUE(parser.feed(noise, sizeof(noise)).empty());
  EXPECT_TRUE(parser.feed(corrupt.data(), corrupt.size()).empty());
  EXPECT_TRUE(parser.feed(bytes.data(), 7).empty());
  auto frames = parser.feed(bytes.data()+7, bytes.size()-7);
  ASSERT_EQ(frames.size(), 1U); EXPECT_EQ(frames[0].sequence, 42U); EXPECT_EQ(frames[0].session, 123U);
  const auto duplicate = bytes; bytes.insert(bytes.end(), duplicate.begin(), duplicate.end());
  EXPECT_EQ(parser.feed(bytes.data(), bytes.size()).size(), 2U);
}
TEST(Protocol, SequenceWrapAndJointOrder)
{
  EXPECT_TRUE(newer(0, 0xffffffffU)); EXPECT_FALSE(newer(3, 3)); EXPECT_FALSE(newer(2, 3));
  EXPECT_EQ(names()[8], "A2_J1"); EXPECT_EQ(names()[16], "A2_gripper_joint");
}
