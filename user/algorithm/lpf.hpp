/**
 * @file lpf.hpp
 * @brief 一阶低通 p(n) = c·q(n) + (1 - c)·p(n - 1)（原 filter.c 的 LPFilter，逐位照搬）
 */

#ifndef __LPF_HPP__
#define __LPF_HPP__

/** @brief 一阶低通滤波器（系数按"每次调用"给出，与调用频率相关） */
struct Lpf
{
  float coefficient; ///< 滤波系数 c
  float last_output; ///< 上一次输出
  float output;      ///< 本次输出

  explicit Lpf(float c = 1.0f) : coefficient(c), last_output(0.0f), output(0.0f) {}

  /** @brief 输入一个采样，返回滤波结果 */
  float calc(float sampling)
  {
    output      = coefficient * sampling + (1.0f - coefficient) * last_output;
    last_output = output;
    return output;
  }
};

#endif // __LPF_HPP__
