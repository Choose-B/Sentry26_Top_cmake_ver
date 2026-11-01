/**
 * @file pitch_gravity.hpp
 * @brief Pitch 重力前馈：RLS 在线辨识重力矩模型参数（初值取原固定拟合参数）
 *
 * @details 原 PitchFF_Gravity 的固定模型：τ_g = a·cos(θ + b) + c，θ = −pitch（rad，先限幅到 [−37°, 30°]），
 *          a = 0.95、b = −0.07、c = −0.027。它对 b 非线性，展开成对参数线性的形式：
 *
 *            τ_g = w₁·cosθ + w₂·sinθ + w₃，  x = [cosθ, sinθ, 1]ᵀ，  w = [a·cos b, −a·sin b, c]ᵀ
 *
 *          用 Rls<3, 1> 在线估计 w，初值就是上式由固定参数算出的 w（init() 后、辨识前输出与原固定前馈完全相同）。
 *
 * @details 观测：云台准静止时，施加的总力矩（上一拍发给电机的 pitch_torque）≈ 重力矩（加上静摩擦，RLS 平均掉）。
 *          只在以下条件同时满足时才更新，避免把惯性力矩 / 顶限位 / 饱和当成重力：
 *            - 电机处于使能状态、IMU 姿态有效（六轴）；
 *            - |角速度| < still_speed 连续 still_ms 以上（角加速度也就小）；
 *            - |目标角 − 实际角| < max_angle_error（PID 已收敛，不是顶着限位）；
 *            - |施加力矩| < saturation_torque（输出没被 ±8 Nm 限幅截断）。
 *
 * @note 激励：长时间停在同一角度时只有 x 的一个方向被激励，三个参数不可辨识，但这个角度上的预测仍然准确；
 *       未激励方向的协方差由 Rls 的 tr(P) 上限挡住不会爆炸。换角度停留后其余方向再收敛。
 * @note 安全：前馈输出限幅 ±ff_limit；RLS 内部遇到非有限值会丢弃样本、保持参数不变。
 * @note 调试：weights() 为当前 w；rls() 里有更新 / 丢弃 / 协方差重置计数与最近先验误差（Nm）；
 *       gate() 按原因统计每个样本被挡在哪一关（调试器看 _gate），不收敛时先看它。
 */

#ifndef __PITCH_GRAVITY_HPP__
#define __PITCH_GRAVITY_HPP__

#include "rls.hpp"
#include "status.hpp"

#include <stdint.h>

class PitchGravity
{
public:
  /** @brief observe() 的样本去向计数（只增不减） */
  struct GateDiag
  {
    uint32_t invalid;   ///< 电机未使能 / 离线，或 IMU 姿态无效
    uint32_t moving;    ///< |角速度| 超限
    uint32_t settling;  ///< 静止但还没满 still_ms
    uint32_t tracking;  ///< |目标角 − 实际角| 超限
    uint32_t saturated; ///< |施加力矩| 超限
    uint32_t rejected;  ///< RLS 拒收（非有限值）
    uint32_t accepted;  ///< 成功更新
  };

  struct Config
  {
    float    lambda;            ///< RLS 遗忘因子
    float    p0;                ///< RLS 初始协方差 p0·I（越大越不信初值、收敛越快也越抖）
    float    still_speed;       ///< 准静止判定：|角速度| 上限（rad/s）
    uint32_t still_ms;          ///< 准静止需持续的拍数（control() 每拍调一次 observe()）
    float    max_angle_error;   ///< |目标角 − 实际角| 上限（度）
    float    saturation_torque; ///< |施加力矩| 上限（Nm），超过视为被限幅截断
    float    ff_limit;          ///< 前馈输出限幅（Nm）

    // TODO(上车调参)：以下默认值是按原固定模型量级（≈ 1 Nm）给的起点
    Config(float lambda = 0.9995f, float p0 = 1.0f, float still_speed = 0.05f, uint32_t still_ms = 100U,
           float max_angle_error = 1.0f, float saturation_torque = 7.5f, float ff_limit = 2.0f)
      : lambda(lambda), p0(p0), still_speed(still_speed), still_ms(still_ms), max_angle_error(max_angle_error),
        saturation_torque(saturation_torque), ff_limit(ff_limit)
    {
    }
  };

  explicit PitchGravity(const Config &config = Config());

  /** @brief 权矢量置为固定模型对应的初值、协方差 p0·I */
  Status init(void);

  /**
   * @brief 重力前馈 τ_g = wᵀ·x(θ)
   * @param pitch_deg pitch 角（度，与原 PitchFF_Gravity 的入参相同：IMU roll）
   * @return Nm，已限幅 ±ff_limit
   */
  float feedforward(float pitch_deg) const;

  /**
   * @brief 每个控制拍喂一个样本，满足准静止条件才更新 RLS
   * @param pitch_deg      当前 pitch 角（度）
   * @param target_deg     当前目标角（度）
   * @param speed          当前 pitch 角速度（rad/s）
   * @param applied_torque 上一拍实际发给电机的力矩（Nm）
   * @param valid          电机使能且 IMU 姿态有效
   * @return true 本拍更新了参数
   */
  bool observe(float pitch_deg, float target_deg, float speed, float applied_torque, bool valid);

  /** @brief 当前权矢量 [w₁, w₂, w₃]ᵀ */
  const MatrixF32<3, 1> &weights(void) const { return _rls.omega(); }

  const Rls<3, 1> &rls(void) const { return _rls; }

  const GateDiag &gate(void) const { return _gate; }

  /** @brief 原固定拟合参数 τ = a·cos(θ + b) + c */
  static constexpr float FIXED_A = 0.95f;
  static constexpr float FIXED_B = -0.07f;
  static constexpr float FIXED_C = -0.027f;

private:
  /** @brief 回归向量 x = [cosθ, sinθ, 1]ᵀ，θ = −pitch 限幅到 [−37°, 30°]（与原模型一致） */
  static MatrixF32<3, 1> regressor(float pitch_deg);

  Config    _config;
  Rls<3, 1> _rls;
  uint32_t  _still_cnt;
  GateDiag  _gate;
};

#endif // __PITCH_GRAVITY_HPP__
