#pragma once

#include <array>
#include <cstdint>

namespace can_ros2_control::ruiyan
{
inline constexpr uint8_t kRead = 0xA0;
inline constexpr uint8_t kMove = 0xAA;
inline constexpr uint16_t kPositionMax = 4095;
inline constexpr uint16_t kSpeedScale = 2000;
inline constexpr uint16_t kCurrentScale = 1000;

struct Target
{
  uint16_t position;
  uint16_t speed;
  uint16_t current;

  bool operator==(const Target& other) const
  {
    return position == other.position && speed == other.speed && current == other.current;
  }
};

struct Feedback
{
  uint8_t fault;
  uint16_t position;
  int16_t velocity;
  int16_t current;
  uint16_t touch;
};

inline std::array<uint8_t, 7> encode(const Target& target)
{
  return {
    kMove, static_cast<uint8_t>(target.position), static_cast<uint8_t>(target.position >> 8),
    static_cast<uint8_t>(target.speed), static_cast<uint8_t>(target.speed >> 8),
    static_cast<uint8_t>(target.current), static_cast<uint8_t>(target.current >> 8)};
}

inline int16_t signed12(uint16_t value)
{
  return static_cast<int16_t>(static_cast<int>(value ^ 0x800U) - 0x800);
}

inline Feedback decode(const uint8_t* data)
{
  uint64_t fields = 0;
  for (unsigned i = 0; i < 6; ++i)
  {
    fields |= static_cast<uint64_t>(data[i + 2]) << (8 * i);
  }
  return {
    data[1], static_cast<uint16_t>(fields & 0xFFFU), signed12((fields >> 12) & 0xFFFU),
    signed12((fields >> 24) & 0xFFFU), static_cast<uint16_t>(fields >> 36)};
}
}  // namespace can_ros2_control::ruiyan
