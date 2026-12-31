#ifndef __PYRO_GIMBAL_H__
#define __PYRO_GIMBAL_H__

#include "pyro_algo_pid.h"
#include "pyro_module_base.h"
#include "pyro_motor_base.h"

namespace pyro
{

// =========================================================
// 1. 命令定义
// =========================================================
struct gimbal_cmd_t final : public cmd_base_t
{
    float pitch_rate;  // Pitch轴目标角速度 rad/s (来自遥控器摇杆Y)
    float yaw_rate;    // Yaw轴目标角速度 rad/s (来自遥控器摇杆X)
    bool lock_toggle;  // 锁紧电机位置切换标志

    // 自瞄模式相关
    bool autoaim_mode;      // 自瞄模式标志
    float target_pitch_imu; // 自瞄目标pitch (IMU绝对角度)
    float target_yaw_imu;   // 自瞄目标yaw (IMU绝对角度)

    gimbal_cmd_t() : pitch_rate(0), yaw_rate(0), lock_toggle(false),
                     autoaim_mode(false), target_pitch_imu(0), target_yaw_imu(0) {}
};

// =========================================================
// 2. 依赖定义 (电机句柄 + PID句柄)
// =========================================================
struct gimbal_deps_t
{
    struct motor_deps_t
    {
        motor_base_t *pitch{nullptr};  // Pitch轴 DM4310 (CAN2)
        motor_base_t *yaw{nullptr};    // Yaw轴 DM4310 (CAN2)
        motor_base_t *lock{nullptr};   // 锁紧电机 DM4310 (CAN2)
    };

    struct pid_deps_t
    {
        // Pitch轴: 位置环 + 速度环
        pid_t *pitch_pos_pid{nullptr};
        pid_t *pitch_spd_pid{nullptr};

        // Yaw轴: 位置环 + 速度环
        pid_t *yaw_pos_pid{nullptr};
        pid_t *yaw_spd_pid{nullptr};

        // 锁紧电机: 位置环 + 速度环
        pid_t *lock_pos_pid{nullptr};
        pid_t *lock_spd_pid{nullptr};
    };

    motor_deps_t motor_deps{};
    pid_deps_t   pid_deps{};
};

// =========================================================
// 3. 运行时数据上下文
// =========================================================
struct gimbal_data_ctx_t
{
    // --- Pitch轴 ---
    float current_pitch_rad{0};
    float current_pitch_radps{0};
    float target_pitch_rad{0};
    float target_pitch_radps{0};
    float out_pitch_torque{0};

    // --- Yaw轴 ---
    float current_yaw_rad{0};
    float current_yaw_radps{0};
    float target_yaw_rad{0};
    float target_yaw_radps{0};
    float out_yaw_torque{0};

    // --- 锁紧电机 ---
    float current_lock_rad{0};
    float current_lock_radps{0};
    float target_lock_rad{0};
    float target_lock_radps{0};
    float out_lock_torque{0};
    bool lock_state{false};  // false=位置1, true=位置2

    // --- IMU数据 ---
    float pitch_imu_rad{0};
    float pitch_imu_radps{0};
    float yaw_imu_rad{0};
    float yaw_imu_radps{0};
    float roll_imu_rad{0};
};

// =========================================================
// 4. 上下文聚合
// =========================================================
struct gimbal_context_t
{
    gimbal_deps_t::motor_deps_t motor;
    gimbal_deps_t::pid_deps_t   pid;
    gimbal_data_ctx_t           data;
    gimbal_cmd_t               *cmd{};
};

// =========================================================
// 5. ModuleParams 聚合类型
// =========================================================
struct gimbal_module_params_t
{
    using CmdType    = gimbal_cmd_t;
    using ModuleDeps = gimbal_deps_t;
    using ModuleCtx  = gimbal_context_t;
};

// =========================================================
// 6. 云台模块
// =========================================================
class gimbal_t final : public module_base_t<gimbal_t, gimbal_module_params_t>
{
    friend class module_base_t<gimbal_t, gimbal_module_params_t>;

  public:
    gimbal_t(const gimbal_t &)            = delete;
    gimbal_t &operator=(const gimbal_t &) = delete;
    using data_ctx_t = gimbal_data_ctx_t;

  private:
    gimbal_t();
    ~gimbal_t() override = default;

    // --- 基类接口实现 ---
    status_t _init() override;
    void     _update_feedback() override;
    void     _fsm_execute() override;

    // --- 私有控制方法 ---
    void _gimbal_control();
    void _send_motor_command() const;

    // --- FSM 状态定义 ---
    using owner = gimbal_t;

    struct state_passive_t final : public state_t<owner>
    {
        void enter(owner *o) override;
        void execute(owner *o) override;
        void exit(owner *o) override;
    };

    struct state_active_t final : public state_t<owner>
    {
        void enter(owner *o) override;
        void execute(owner *o) override;
        void exit(owner *o) override;
    };

    state_passive_t _state_passive;
    state_active_t  _state_active;
    fsm_t<owner>    _main_fsm;
};

} // namespace pyro

#endif // __PYRO_GIMBAL_H__
