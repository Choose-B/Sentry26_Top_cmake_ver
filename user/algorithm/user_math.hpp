/**
 * @file user_math.hpp
 * @brief 原工程 user_lib 里实际用到的小工具（限幅、定点编解码、快速平方根倒数），行为逐位照搬
 */

#ifndef __USER_MATH_HPP__
#define __USER_MATH_HPP__

#include <stdint.h>
#include <string.h>

/** @brief 浮点限幅 */
static inline float float_constrain(float value, float min_value, float max_value)
{
  if (value < min_value)
  {
    return min_value;
  }
  if (value > max_value)
  {
    return max_value;
  }
  return value;
}

/** @brief int16 限幅 */
static inline int16_t int16_constrain(int16_t value, int16_t min_value, int16_t max_value)
{
  if (value < min_value)
  {
    return min_value;
  }
  if (value > max_value)
  {
    return max_value;
  }
  return value;
}

/** @brief 浮点 → 无符号定点（达妙 MIT 协议） */
static inline int float_to_uint(float x, float x_min, float x_max, int bits)
{
  const float span   = x_max - x_min;
  const float offset = x_min;
  return static_cast<int>((x - offset) * (static_cast<float>((1 << bits) - 1)) / span);
}

/** @brief 无符号定点 → 浮点（达妙 MIT / 达妙 IMU 协议） */
static inline float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
  const float span   = x_max - x_min;
  const float offset = x_min;
  return (static_cast<float>(x_int)) * span / (static_cast<float>((1 << bits) - 1)) + offset;
}

/** @brief 快速平方根倒数（原 invSqrt；用 memcpy 代替指针强转，避免严格别名 UB） */
static inline float inv_sqrt(float x)
{
  const float halfx = 0.5f * x;
  float       y     = x;
  int32_t     i;
  memcpy(&i, &y, sizeof(i));
  i = 0x5f3759df - (i >> 1);
  memcpy(&y, &i, sizeof(y));
  y = y * (1.5f - (halfx * y * y));
  return y;
}

#endif // __USER_MATH_HPP__
