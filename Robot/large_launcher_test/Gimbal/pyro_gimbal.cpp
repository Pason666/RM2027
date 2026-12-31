#include "pyro_gimbal.h"
#include "gimbal_config.h"
#include "pyro_core_def.h"
#include "pyro_ins.h"
#include "FreeRTOS.h"
#include "task.h"
#include <cmath>

// 全局探针变量：用于调试和监测
    float g_pitch_position = 0.0f;      // Pitch轴当前位置 (rad)
    float g_pitch_velocity = 0.0f;      // Pitch轴当前速度 (rad/s)
    float g_pitch_target = 0.0f;        // Pitch轴目标位置 (rad)
    float g_pitch_torque = 0.0f;        // Pitch轴输出力矩 (Nm)

    float g_yaw_position = 0.0f;        // Yaw轴当前位置 (rad)
    float g_yaw_velocity = 0.0f;        // Yaw轴当前速度 (rad/s)
    float g_yaw_target = 0.0f;          // Yaw轴目标位置 (rad)
    float g_yaw_torque = 0.0f;          // Yaw轴输出力矩 (Nm)

    float g_lock_position = 0.0f;       // 锁紧电机当前位置 (rad)
    float g_lock_velocity = 0.0f;       // 锁紧电机当前速度 (rad/s)
    float g_lock_target = 0.0f;         // 锁紧电机目标位置 (rad)
    float g_lock_torque = 0.0f;         // 锁紧电机输出力矩 (Nm)
    bool g_lock_state = false;          // 锁紧电机状态 (false=位置1, true=位置2)

    // IMU 监视变量
    float g_pitch_imu_rad = 0.0f;       // Pitch轴 IMU 角度 (rad)
    float g_pitch_imu_radps = 0.0f;     // Pitch轴 IMU 角速度 (rad/s)
    float g_yaw_imu_rad = 0.0f;         // Yaw轴 IMU 角度 (rad)
    float g_yaw_imu_radps = 0.0f;       // Yaw轴 IMU 角速度 (rad/s)
    float g_roll_imu_rad = 0.0f;        // Roll轴 IMU 角度 (rad)


namespace pyro
{

// 辅助函数: 将角度归一化到 [-PI, PI]
static inline float normalize_angle(float angle)
{
    while (angle > PI)
        angle -= 2.0f * PI;
    while (angle < -PI)
        angle += 2.0f * PI;
    return angle;
}

// =========================================================
// 构造函数
// =========================================================
gimbal_t::gimbal_t()
    : module_base_t("gimbal")
{
    _ctx.data = {};
}

// =========================================================
// 初始化回调: 将依赖复制到上下文
// =========================================================
status_t gimbal_t::_init()
{
    _ctx.motor = _module_deps.motor_deps;
    _ctx.pid   = _module_deps.pid_deps;

    return PYRO_OK;
}

// =========================================================
// 传感器反馈更新
// =========================================================
void gimbal_t::_update_feedback()
{
    // 更新电机反馈
    _ctx.motor.pitch->update_feedback();
    _ctx.motor.yaw->update_feedback();
    _ctx.motor.lock->update_feedback();

    // Pitch轴当前位置和角速度
    _ctx.data.current_pitch_radps = _ctx.motor.pitch->get_current_rotate();
    _ctx.data.current_pitch_rad = _ctx.motor.pitch->get_current_position();

    // Yaw轴当前位置和角速度
    _ctx.data.current_yaw_radps = _ctx.motor.yaw->get_current_rotate();
    _ctx.data.current_yaw_rad = _ctx.motor.yaw->get_current_position();

    // 锁紧电机当前位置和角速度
    _ctx.data.current_lock_radps = _ctx.motor.lock->get_current_rotate();
    _ctx.data.current_lock_rad = _ctx.motor.lock->get_current_position();

    // 读取 IMU 数据
    if (ins_drv_t::get_instance())
    {
        ins_drv_t::get_instance()->get_rads_n(&_ctx.data.yaw_imu_rad,
                                              &_ctx.data.pitch_imu_rad,
                                              &_ctx.data.roll_imu_rad);
        ins_drv_t::get_instance()->get_gyro_b(&_ctx.data.yaw_imu_radps,
                                              &_ctx.data.pitch_imu_radps,
                                              nullptr);
    }

    // 更新全局探针变量
    g_pitch_position = _ctx.data.current_pitch_rad;
    g_pitch_velocity = _ctx.data.current_pitch_radps;
    g_pitch_target = _ctx.data.target_pitch_rad;
    g_pitch_torque = _ctx.data.out_pitch_torque;

    g_yaw_position = _ctx.data.current_yaw_rad;
    g_yaw_velocity = _ctx.data.current_yaw_radps;
    g_yaw_target = _ctx.data.target_yaw_rad;
    g_yaw_torque = _ctx.data.out_yaw_torque;

    g_lock_position = _ctx.data.current_lock_rad;
    g_lock_velocity = _ctx.data.current_lock_radps;
    g_lock_target = _ctx.data.target_lock_rad;
    g_lock_torque = _ctx.data.out_lock_torque;
    g_lock_state = _ctx.data.lock_state;

    // 更新 IMU 全局监视变量
    g_pitch_imu_rad = _ctx.data.pitch_imu_rad;
    g_pitch_imu_radps = _ctx.data.pitch_imu_radps;
    g_yaw_imu_rad = _ctx.data.yaw_imu_rad;
    g_yaw_imu_radps = _ctx.data.yaw_imu_radps;
    g_roll_imu_rad = _ctx.data.roll_imu_rad;
}

// =========================================================
// 云台控制 (Pitch + Yaw 双轴 位置环 → 速度环)
//   摇杆非零: 积分目标位置 → PID跟踪
//   摇杆归零: PID锁位 (位置环锁当前目标不动)
// =========================================================
void gimbal_t::_gimbal_control()
{
    constexpr float CTRL_DT = 0.001f; // 1ms

    // 判断是否为自瞄模式
    if (_ctx.cmd->autoaim_mode)
    {
        // 自瞄模式：使用 PC 下发的 IMU 绝对角度作为目标
        if (fabs(_ctx.cmd->target_pitch_imu) < PI && fabs(_ctx.cmd->target_yaw_imu) < PI)
        {
            // PC 数据有效，使用绝对角度控制
            _ctx.data.target_pitch_rad = _ctx.cmd->target_pitch_imu;
            _ctx.data.target_yaw_rad = _ctx.cmd->target_yaw_imu;
        }
        else
        {
            // PC 数据无效或离线，保持当前 IMU 角度
            _ctx.data.target_pitch_rad = _ctx.data.pitch_imu_rad;
            _ctx.data.target_yaw_rad = _ctx.data.yaw_imu_rad;
        }

        // 自瞄模式下基于 IMU 进行控制
        // Pitch 控制（使用 IMU 反馈）
        float pitch_error = _ctx.data.target_pitch_rad - _ctx.data.pitch_imu_rad;
        _ctx.data.target_pitch_radps =
            _ctx.pid.pitch_pos_pid->calculate(0.0f, pitch_error);
        _ctx.data.out_pitch_torque =
            _ctx.pid.pitch_spd_pid->calculate(_ctx.data.target_pitch_radps,
                                              _ctx.data.pitch_imu_radps);

        // Yaw 控制（使用 IMU 反馈）
        float yaw_error = _ctx.data.target_yaw_rad - _ctx.data.yaw_imu_rad;
        yaw_error = normalize_angle(yaw_error);
        _ctx.data.target_yaw_radps =
            _ctx.pid.yaw_pos_pid->calculate(0.0f, yaw_error);
        _ctx.data.out_yaw_torque =
            _ctx.pid.yaw_spd_pid->calculate(_ctx.data.target_yaw_radps,
                                            _ctx.data.yaw_imu_radps);
    }
    else
    {
        // 手动模式：摇杆角速度 → 位置积分 → 基于 IMU 闭环

        // --- Pitch轴: 摇杆角速度 → IMU 位置积分 → IMU 位置环 → IMU 速度环 ---
        _ctx.data.target_pitch_rad += _ctx.cmd->pitch_rate * CTRL_DT;

        // 限制pitch目标位置在允许范围内（基于 IMU 角度限制）
        if (_ctx.data.target_pitch_rad < PITCH_MIN_IMU_RAD)
            _ctx.data.target_pitch_rad = PITCH_MIN_IMU_RAD;
        if (_ctx.data.target_pitch_rad > PITCH_MAX_IMU_RAD)
            _ctx.data.target_pitch_rad = PITCH_MAX_IMU_RAD;

        // 基于 IMU 反馈的串级控制
        float pitch_error = _ctx.data.target_pitch_rad - _ctx.data.pitch_imu_rad;
        _ctx.data.target_pitch_radps =
            _ctx.pid.pitch_pos_pid->calculate(pitch_error, 0.0f);
        _ctx.data.out_pitch_torque =
            _ctx.pid.pitch_spd_pid->calculate(_ctx.data.target_pitch_radps,
                                              _ctx.data.pitch_imu_radps);

        // --- Yaw轴: 摇杆角速度 → IMU 位置积分 → 归一化 → IMU 位置环 → IMU 速度环 ---
        _ctx.data.target_yaw_rad += _ctx.cmd->yaw_rate * CTRL_DT;

        // 将目标角度归一化到 [-PI, PI] 范围
        _ctx.data.target_yaw_rad = normalize_angle(_ctx.data.target_yaw_rad);

        // 计算最短路径的角度误差（基于 IMU）
        float yaw_error = _ctx.data.target_yaw_rad - _ctx.data.yaw_imu_rad;
        yaw_error = normalize_angle(yaw_error);

        _ctx.data.target_yaw_radps =
            _ctx.pid.yaw_pos_pid->calculate(yaw_error, 0.0f);
        _ctx.data.out_yaw_torque =
            _ctx.pid.yaw_spd_pid->calculate(_ctx.data.target_yaw_radps,
                                            _ctx.data.yaw_imu_radps);
    }

    // --- 锁紧电机: 检测切换命令 → 位置环 → 速度环 ---
    if (_ctx.cmd->lock_toggle)
    {
        _ctx.data.lock_state = !_ctx.data.lock_state;
        _ctx.data.target_lock_rad = _ctx.data.lock_state ? LOCK_POSITION_2 : LOCK_POSITION_1;
        _ctx.cmd->lock_toggle = false;  // 清除切换标志，避免重复触发
    }

    _ctx.data.target_lock_radps =
        _ctx.pid.lock_pos_pid->calculate(_ctx.data.target_lock_rad,
                                          _ctx.data.current_lock_rad);
    _ctx.data.out_lock_torque =
        _ctx.pid.lock_spd_pid->calculate(_ctx.data.target_lock_radps,
                                          _ctx.data.current_lock_radps);
}

// =========================================================
// 发送电机扭矩命令
// =========================================================
void gimbal_t::_send_motor_command() const
{
    _ctx.motor.pitch->send_torque(_ctx.data.out_pitch_torque);
    _ctx.motor.yaw->send_torque(_ctx.data.out_yaw_torque);
    _ctx.motor.lock->send_torque(_ctx.data.out_lock_torque);
}

// =========================================================
// 状态机执行 (每1ms调用一次)
// =========================================================
void gimbal_t::_fsm_execute()
{
    _ctx.cmd = &_current_cmd;

    if (cmd_base_t::mode_t::PASSIVE == _ctx.cmd->mode)
        _main_fsm.change_state(&_state_passive);
    else if (cmd_base_t::mode_t::ACTIVE == _ctx.cmd->mode)
        _main_fsm.change_state(&_state_active);

    _main_fsm.execute(this);
}

// =========================================================
// PASSIVE 状态实现
// =========================================================
void gimbal_t::state_passive_t::enter(owner *o)
{
    // 进入PASSIVE: 清除PID积分
    o->_ctx.pid.pitch_pos_pid->clear();
    o->_ctx.pid.pitch_spd_pid->clear();
    o->_ctx.pid.yaw_pos_pid->clear();
    o->_ctx.pid.yaw_spd_pid->clear();
    o->_ctx.pid.lock_pos_pid->clear();
    o->_ctx.pid.lock_spd_pid->clear();

    // 使能电机（达妙电机需要使能才能收到反馈）
    o->_ctx.motor.pitch->disable();
    o->_ctx.motor.yaw->disable();
    o->_ctx.motor.lock->disable();
}

void gimbal_t::state_passive_t::execute(owner *o)
{
    // PASSIVE状态: 保持使能，输出零力矩
    o->_ctx.data.out_pitch_torque = 0.0f;
    o->_ctx.data.out_yaw_torque = 0.0f;
    o->_ctx.data.out_lock_torque = 0.0f;
    o->_send_motor_command();
}

void gimbal_t::state_passive_t::exit(owner *o)
{
    // 退出PASSIVE: 保持使能状态
    // 不需要额外操作，电机已经使能
}

// =========================================================
// ACTIVE 状态实现
// =========================================================
void gimbal_t::state_active_t::enter(owner *o)
{
    // 进入ACTIVE: 初始化目标位置为当前 IMU 位置，避免上电大幅转动
    o->_ctx.data.target_pitch_rad = o->_ctx.data.pitch_imu_rad;
    o->_ctx.data.target_yaw_rad = o->_ctx.data.yaw_imu_rad;
    o->_ctx.data.target_lock_rad = o->_ctx.data.current_lock_rad;

    // 清除PID积分
    o->_ctx.pid.pitch_pos_pid->clear();
    o->_ctx.pid.pitch_spd_pid->clear();
    o->_ctx.pid.yaw_pos_pid->clear();
    o->_ctx.pid.yaw_spd_pid->clear();
    o->_ctx.pid.lock_pos_pid->clear();
    o->_ctx.pid.lock_spd_pid->clear();

    o->_ctx.motor.pitch->enable();
    o->_ctx.motor.yaw->enable();
    o->_ctx.motor.lock->enable();
}

void gimbal_t::state_active_t::execute(owner *o)
{
    // ACTIVE状态: 执行云台控制
    o->_gimbal_control();
    o->_send_motor_command();
}

void gimbal_t::state_active_t::exit(owner *o)
{
    // 退出ACTIVE: 清除PID
    o->_ctx.pid.pitch_pos_pid->clear();
    o->_ctx.pid.pitch_spd_pid->clear();
    o->_ctx.pid.yaw_pos_pid->clear();
    o->_ctx.pid.yaw_spd_pid->clear();
    o->_ctx.pid.lock_pos_pid->clear();
    o->_ctx.pid.lock_spd_pid->clear();
}

} // namespace pyro
