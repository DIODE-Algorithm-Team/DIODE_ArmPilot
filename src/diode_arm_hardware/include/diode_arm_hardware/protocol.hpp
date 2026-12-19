#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace diode_arm_hardware::wire
{
constexpr std::size_t JOINTS = 17, HEADER = 14, MAX_PAYLOAD = 256;
constexpr uint8_t HELLO = 1, ENABLE = 2, STOP = 3, COMMAND = 0x10;
constexpr uint8_t HELLO_ACK = 0x81, STATE = 0x90;
constexpr uint16_t READY = 1, ENABLED = 2, ESTOP = 4, VELOCITY_VALID = 8;
inline std::array<std::string, JOINTS> names()
{
  return {"J0", "A1_J1", "A1_J2", "A1_J3", "A1_J4", "A1_J5", "A1_J6", "A1_J7",
    "A2_J1", "A2_J2", "A2_J3", "A2_J4", "A2_J5", "A2_J6", "A2_J7",
    "A1_gripper_joint", "A2_gripper_joint"};
}
inline void put16(std::vector<uint8_t> & b, uint16_t v)
{b.push_back(v & 255); b.push_back(v >> 8);}
inline void put32(std::vector<uint8_t> & b, uint32_t v)
{for (int i = 0; i < 4; ++i) {b.push_back((v >> (8*i)) & 255);}}
inline uint16_t u16(const uint8_t * p) {return p[0] | (uint16_t(p[1]) << 8);}
inline uint32_t u32(const uint8_t * p)
{return p[0] | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);}
inline void putFloat(std::vector<uint8_t> & b, float v)
{static_assert(sizeof(float) == 4); uint32_t bits; std::memcpy(&bits, &v, 4); put32(b, bits);}
inline float f32(const uint8_t * p)
{auto bits = u32(p); float value; std::memcpy(&value, &bits, 4); return value;}
inline uint32_t crc32(const uint8_t * data, std::size_t size)
{
  uint32_t crc = 0xffffffffU;
  for (std::size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int j = 0; j < 8; ++j) {crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320U : 0U);}
  }
  return crc ^ 0xffffffffU;
}
inline bool newer(uint32_t value, uint32_t previous)
{const uint32_t delta = value - previous; return delta != 0 && delta < 0x80000000U;}
struct Frame {uint8_t type; uint32_t session, sequence; std::vector<uint8_t> payload;};
inline std::vector<uint8_t> encode(const Frame & f)
{
  std::vector<uint8_t> b{0xa5, 0x5a, 1, f.type};
  put32(b, f.session); put32(b, f.sequence); put16(b, f.payload.size());
  b.insert(b.end(), f.payload.begin(), f.payload.end()); put32(b, crc32(b.data(), b.size()));
  return b;
}
class Parser
{
  std::vector<uint8_t> buffer_;
public:
  std::vector<Frame> feed(const uint8_t * data, std::size_t size)
  {
    buffer_.insert(buffer_.end(), data, data + size);
    std::vector<Frame> out;
    while (buffer_.size() >= HEADER + 4) {
      const auto * p = buffer_.data();
      const auto length = u16(p + 12);
      if (p[0] != 0xa5 || p[1] != 0x5a || p[2] != 1 || length > MAX_PAYLOAD) {
        buffer_.erase(buffer_.begin()); continue;
      }
      const auto total = HEADER + length + 4;
      if (buffer_.size() < total) {break;}
      if (u32(p + HEADER + length) != crc32(p, HEADER + length)) {
        buffer_.erase(buffer_.begin()); continue;
      }
      out.push_back({p[3], u32(p + 4), u32(p + 8), {p + HEADER, p + HEADER + length}});
      buffer_.erase(buffer_.begin(), buffer_.begin() + total);
    }
    return out;
  }
};
}  // namespace diode_arm_hardware::wire
