#include "pitch_gravity.hpp"

#include "user_math.hpp"

#include <math.h>


static constexpr float DEG_TO_RAD = 3.1415926f / 180.0f;
static constexpr float THETA_MIN  = -37.0f; ///< θ 限幅（度），与原 PitchFF_Gravity 一致
static constexpr float THETA_MAX  = 30.0f;


PitchGravity::PitchGravity(const Config &config)
  : _config(config), _rls({config.lambda, config.p0}), _still_cnt(0U), _gate()
{
}


Status PitchGravity::init(void)
{
  // a·cos(θ + b) = (a·cos b)·cosθ + (−a·sin b)·sinθ
  const float w0[3] = {FIXED_A * cosf(FIXED_B), -FIXED_A * sinf(FIXED_B), FIXED_C};
  _still_cnt        = 0U;
  return _rls.init(MatrixF32<3, 1>::from_array(w0));
}


MatrixF32<3, 1> PitchGravity::regressor(float pitch_deg)
{
  const float theta = float_constrain(-pitch_deg, THETA_MIN, THETA_MAX) * DEG_TO_RAD;
  const float x[3]  = {cosf(theta), sinf(theta), 1.0f};
  return MatrixF32<3, 1>::from_array(x);
}


float PitchGravity::feedforward(float pitch_deg) const
{
  const float tau = _rls.predict(regressor(pitch_deg)).scalar();
  if (!isfinite(tau))
  {
    return 0.0f;
  }
  return float_constrain(tau, -_config.ff_limit, _config.ff_limit);
}


bool PitchGravity::observe(float pitch_deg, float target_deg, float speed, float applied_torque, bool valid)
{
  if (!valid)
  {
    _still_cnt = 0U;
    _gate.invalid++;
    return false;
  }
  if (!(fabsf(speed) < _config.still_speed))
  {
    _still_cnt = 0U;
    _gate.moving++;
    return false;
  }
  if (_still_cnt < _config.still_ms)
  {
    _still_cnt++;
    _gate.settling++;
    return false;
  }
  if (!(fabsf(target_deg - pitch_deg) < _config.max_angle_error))
  {
    _gate.tracking++;
    return false;
  }
  if (!(fabsf(applied_torque) < _config.saturation_torque))
  {
    _gate.saturated++;
    return false;
  }
  const float y[1] = {applied_torque};
  if (_rls.update(regressor(pitch_deg), MatrixF32<1, 1>::from_array(y)) != Status::OK)
  {
    _gate.rejected++;
    return false;
  }
  _gate.accepted++;
  return true;
}
