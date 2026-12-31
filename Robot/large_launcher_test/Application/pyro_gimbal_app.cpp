/**
 * @file pyro_gimbal_app.cpp
 * @brief 云台应用层
 *
 * 遥控器操作:
 *   SW_R UP    → PASSIVE (云台失能)
 *   SW_R MID   → ACTIVE  (手动模式)
 *   SW_R DOWN  → ACTIVE  (自瞄模式)
 *
 *   右摇杆Y → Pitch 角速度控制
 *   右摇杆X → Yaw 角速度控制
 *
 * 硬件映射:
 *   CAN2: Pitch DM4310 (ID=0x01) + Yaw DM4310 (ID=0x02)
 */

#include "pyro_module_base.h"
#include "pyro_gimbal.h"
#include "gimbal_config.h"
#include "pyro_dm_motor_drv.h"
#include "pyro_dr16_rc_drv.h"
#include "pyro_vt03_rc_drv.h"
#include "pyro_rc_base_drv.h"
#include "pyro_autoaim_drv.h"

using namespace pyro;

// ========== 任务通知事件位 ==========
constexpr uint32_t EVENT_BIT_LOCK_TOGGLE = (1 << 0);

// ========== 全局句柄 ==========
static TaskHandle_t  gimbal_task_handle = nullptr;
static gimbal_t     *gimbal_ptr         = nullptr;
static gimbal_cmd_t *gimbal_cmd_ptr     = nullptr;
static gimbal_deps_t *gimbal_deps_ptr   = nullptr;

// ========== 拨轮状态记录 ==========
static float prev_wheel_value = 0.0f;

// ========== 函数声明 ==========
static void deps_init();

// ========== 遥控器数据滤波 ==========
static float rcdata_filter(float data)
{
    if (fabsf(data) < 0.1f)
        return 0.0f;
    return data;
}

// ========== 依赖初始化 (电机 + PID) ==========
static void deps_init()
{
    gimbal_deps_ptr = new gimbal_deps_t();

    // ==================== CAN2: 云台电机 ====================
    // Pitch轴: DM4310, CAN2 (MIT 协议)
    gimbal_deps_ptr->motor_deps.pitch =
        new dm_motor_drv_t(0x12, 0x22, can_hub_t::can2);
    static_cast<dm_motor_drv_t *>(gimbal_deps_ptr->motor_deps.pitch)
        ->set_position_range(-PI, PI);
    static_cast<dm_motor_drv_t *>(gimbal_deps_ptr->motor_deps.pitch)
        ->set_rotate_range(-30.0f, 30.0f);
    static_cast<dm_motor_drv_t *>(gimbal_deps_ptr->motor_deps.pitch)
        ->set_torque_range(-10.0f, 10.0f);

    // Yaw轴: DM4310, CAN2 (MIT 协议)
    gimbal_deps_ptr->motor_deps.yaw =
        new dm_motor_drv_t(0x01, 0x00, can_hub_t::can2);
    static_cast<dm_motor_drv_t *>(gimbal_deps_ptr->motor_deps.yaw)
        ->set_position_range(-PI, PI);
    static_cast<dm_motor_drv_t *>(gimbal_deps_ptr->motor_deps.yaw)
        ->set_rotate_range(-30.0f, 30.0f);
    static_cast<dm_motor_drv_t *>(gimbal_deps_ptr->motor_deps.yaw)
        ->set_torque_range(-10.0f, 10.0f);

    // 锁紧电机: DM4310, CAN2 (MIT 协议)
    gimbal_deps_ptr->motor_deps.lock =
        new dm_motor_drv_t(0x13, 0x23, can_hub_t::can2);
    static_cast<dm_motor_drv_t *>(gimbal_deps_ptr->motor_deps.lock)
        ->set_position_range(-PI, PI);
    static_cast<dm_motor_drv_t *>(gimbal_deps_ptr->motor_deps.lock)
        ->set_rotate_range(-30.0f, 30.0f);
    static_cast<dm_motor_drv_t *>(gimbal_deps_ptr->motor_deps.lock)
        ->set_torque_range(-10.0f, 10.0f);

    // ==================== PID 分配 ====================

    // --- Pitch轴: 位置环 + 速度环 (DM4310) ---
    gimbal_deps_ptr->pid_deps.pitch_pos_pid =
        new pid_t(100.0f, 0.08f, 0.2f, 0.8f, 25.0f);
    gimbal_deps_ptr->pid_deps.pitch_spd_pid =
        new pid_t(1.2f, 0.0f, 0.001f, 0.5f, 10.0f);

    // --- Yaw轴: 位置环 + 速度环 (DM4310) ---
    gimbal_deps_ptr->pid_deps.yaw_pos_pid =
        new pid_t(20.0f, 0.08f, 0.8f, 0.8f, 20.0f);
    gimbal_deps_ptr->pid_deps.yaw_spd_pid =
        new pid_t(1.2f, 0.0f, 0.0001f, 0.5f, 7.0f);

    // --- 锁紧电机: 位置环 + 速度环 (DM4310) ---
    gimbal_deps_ptr->pid_deps.lock_pos_pid =
        new pid_t(5.0f, 0.0f, 0.0f, 0.0f, 10.0f);
    gimbal_deps_ptr->pid_deps.lock_spd_pid =
        new pid_t(0.8f, 0.0f, 0.0f, 0.0f, 7.0f);
}

// =========================================================
// 外部C接口 (FreeRTOS任务入口)
// =========================================================
extern "C"
{

void gimbal_thread(void *argument)
{
    while (true)
    {
        // 1ms 超时轮询
        uint32_t notify_val = 0;
        xTaskNotifyWait(0x00, UINT32_MAX, &notify_val, pdMS_TO_TICKS(1));

        // ---- 检查遥控器是否在线 ----
        bool rc_online = false;

        if (vt03_drv_t::instance().check_online())
        {
            rc_online = true;
        }
        else if (dr16_drv_t::instance().check_online())
        {
            rc_online = true;
        }

        if (!rc_online)
        {
            // 遥控器离线: 强制进入 PASSIVE 模式
            gimbal_cmd_ptr->mode = cmd_base_t::mode_t::PASSIVE;
            gimbal_cmd_ptr->pitch_rate = 0.0f;
            gimbal_cmd_ptr->yaw_rate = 0.0f;
            gimbal_cmd_ptr->lock_toggle = false;
            gimbal_ptr->set_command(*gimbal_cmd_ptr);
            continue;
        }

        // ---- 处理 RC 数据 (加读锁) ----
        read_scope_lock lock(rc_drv_t::get_lock());
        const auto &rc = rc_drv_t::read();

        // 判断使用哪个遥控器的开关
        sw_pos_t sw_r;
        if (vt03_drv_t::instance().check_online())
        {
            sw_r = rc.switches.gear.current_pos;
        }
        else
        {
            sw_r = rc.switches.right.current_pos;
        }

        // ---- 锁紧电机切换: 检测拨轮从0增大超过0.5 ----
        float current_wheel_value = rc.axes.wheel;
        bool wheel_triggered = false;

        // 检测拨轮从0附近增大超过0.5的边缘
        if (prev_wheel_value <= 0.5f && current_wheel_value > 0.5f)
        {
            wheel_triggered = true;
        }

        prev_wheel_value = current_wheel_value;
        gimbal_cmd_ptr->lock_toggle = wheel_triggered;

        // ---- 右开关: 模式切换 ----
        if (sw_pos_t::UP == sw_r)
        {
            gimbal_cmd_ptr->mode = cmd_base_t::mode_t::PASSIVE;
            gimbal_cmd_ptr->pitch_rate = 0.0f;
            gimbal_cmd_ptr->yaw_rate = 0.0f;
            gimbal_cmd_ptr->autoaim_mode = false;
        }
        else if (sw_pos_t::DOWN == sw_r)
        {
            // SW_R DOWN → 自瞄模式
            gimbal_cmd_ptr->mode = cmd_base_t::mode_t::ACTIVE;
            gimbal_cmd_ptr->autoaim_mode = true;

            // 检查视觉是否在线
            if (pyro::autoaim_drv_t::get_instance().check_online())
            {
                // 获取 PC 下发的目标角度
                const auto &rx_data = pyro::autoaim_drv_t::get_instance().get_target_data();
                gimbal_cmd_ptr->target_yaw_imu = rx_data.shoot_yaw;
                gimbal_cmd_ptr->target_pitch_imu = -rx_data.shoot_pitch; // 注意符号

                // 自瞄模式下仍然允许微调
                gimbal_cmd_ptr->pitch_rate =
                    -rcdata_filter(rc.axes.ry) * GIMBAL_PITCH_RATE_SCALE * 0.3f;
                gimbal_cmd_ptr->yaw_rate =
                    -rcdata_filter(rc.axes.rx) * GIMBAL_YAW_RATE_SCALE * 0.3f;
            }
            else
            {
                // 视觉离线，降级为手动控制
                gimbal_cmd_ptr->pitch_rate =
                    -rcdata_filter(rc.axes.ry) * GIMBAL_PITCH_RATE_SCALE;
                gimbal_cmd_ptr->yaw_rate =
                    -rcdata_filter(rc.axes.rx) * GIMBAL_YAW_RATE_SCALE;
            }
        }
        else // SW_R MID → 手动模式
        {
            gimbal_cmd_ptr->mode = cmd_base_t::mode_t::ACTIVE;
            gimbal_cmd_ptr->autoaim_mode = false;

            // 右摇杆Y → Pitch 角速度
            gimbal_cmd_ptr->pitch_rate =
                -rcdata_filter(rc.axes.ry) * GIMBAL_PITCH_RATE_SCALE;

            // 右摇杆X → Yaw 角速度（反向）
            gimbal_cmd_ptr->yaw_rate =
                -rcdata_filter(rc.axes.rx) * GIMBAL_YAW_RATE_SCALE;
        }

        gimbal_ptr->set_command(*gimbal_cmd_ptr);

        vTaskDelay(1);
    }
}

void gimbal_init(void *argument)
{
    gimbal_cmd_ptr = new gimbal_cmd_t();
    gimbal_ptr     = gimbal_t::instance();

    deps_init();
    gimbal_ptr->configure(*gimbal_deps_ptr);


    // 创建遥控器命令处理线程
    xTaskCreate(gimbal_thread, "gimbal_thread", 512,
                nullptr, configMAX_PRIORITIES - 1,
                &gimbal_task_handle);

    gimbal_ptr->start();

    vTaskDelete(nullptr);
}

} // extern "C"
