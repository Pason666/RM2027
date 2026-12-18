#ifndef __GIMBAL_CONFIG_H__
#define __GIMBAL_CONFIG_H__

#include <cstdint>

namespace pyro
{

// =========================================================
// 云台物理参数
// =========================================================

/// Pitch轴最小位置限制 (rad)
constexpr float PITCH_MIN_LIMIT = -2.8f;

/// Pitch轴最大位置限制 (rad)
constexpr float PITCH_MAX_LIMIT = -1.8f;

// =========================================================
// 云台控制参数
// =========================================================

/// 摇杆满偏时Pitch轴角速度 (rad/s)
constexpr float GIMBAL_PITCH_RATE_SCALE = 3.14159f * 0.65f;

/// 摇杆满偏时Yaw轴角速度 (rad/s)
constexpr float GIMBAL_YAW_RATE_SCALE = 3.14159f * 0.65f;

// =========================================================
// 锁紧电机参数
// =========================================================

/// 锁紧电机位置1 (解锁位置) (rad)
constexpr float LOCK_POSITION_1 = -1.855f;

/// 锁紧电机位置2 (锁紧位置) (rad)
constexpr float LOCK_POSITION_2 = -1.055f;  // 90度

} // namespace pyro

#endif // __GIMBAL_CONFIG_H__
