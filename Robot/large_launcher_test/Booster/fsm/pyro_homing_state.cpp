#include "pyro_dwt_drv.h"
#include "pyro_large_launcher.h"
#include "large_launcher_config.h"

extern uint32_t g_fsm_state;

namespace pyro
{
void tri_booster_t::fsm_active_t::state_homing_t::enter(owner *owner)
{
    g_fsm_state = 1;  // HOMING

    owner->_ctx.data.homing_jam_start_tick = 0;
    owner->_ctx.data.homing_jam_detected = false;
    owner->_ctx.data.homing_reverse_start_tick = xTaskGetTickCount();
}

void tri_booster_t::fsm_active_t::state_homing_t::execute(owner *owner)
{
    constexpr float HOMING_SPEED = -6.0f;  // 反转速度
    constexpr float JAM_SPEED_THRESHOLD = 1.0f;  // 卡住速度阈值（rad/s）
    constexpr uint32_t JAM_DETECT_TIME_MS = 200;  // 卡住检测时间（ms）
    constexpr float FORWARD_POSITION_THRESHOLD = 0.06f;  // 正转到位误差（rad）

    uint32_t now_tick = xTaskGetTickCount();

    // 阶段1：反转堵转检测
    if (!owner->_ctx.data.homing_jam_detected)
    {
        // 检查反转超时
        if (now_tick - owner->_ctx.data.homing_reverse_start_tick >=
            pdMS_TO_TICKS(HOMING_REVERSE_TIMEOUT_MS))
        {
            // 反转超时，强制进入阶段2
            owner->_ctx.data.homing_jam_detected = true;
            owner->_ctx.data.homing_forward_target =
                owner->_ctx.data.current_trig_rad + HOMING_FORWARD_OFFSET * TRIGGER_FEED_DIR;
            owner->_ctx.data.target_trig_rad = owner->_ctx.data.homing_forward_target;
            return;
        }

        // 拨弹盘反转
        owner->_ctx.data.target_trig_radps = HOMING_SPEED * TRIGGER_FEED_DIR;
        owner->_trigger_speed_control();
        owner->_send_trigger_command();

        // 卡住检测：速度低于阈值
        if (std::abs(owner->_ctx.data.current_trig_radps) < JAM_SPEED_THRESHOLD)
        {
            if (owner->_ctx.data.homing_jam_start_tick == 0)
            {
                owner->_ctx.data.homing_jam_start_tick = now_tick;
            }
            else if (now_tick - owner->_ctx.data.homing_jam_start_tick >=
                     pdMS_TO_TICKS(JAM_DETECT_TIME_MS))
            {
                // 卡住确认 → 进入正转阶段（考虑方向）
                owner->_ctx.data.homing_jam_detected = true;
                owner->_ctx.data.homing_forward_target =
                    owner->_ctx.data.current_trig_rad + HOMING_FORWARD_OFFSET * TRIGGER_FEED_DIR;
                owner->_ctx.data.target_trig_rad = owner->_ctx.data.homing_forward_target;
            }
        }
        else
        {
            // 速度正常，重置计时器
            owner->_ctx.data.homing_jam_start_tick = 0;
        }
    }
    // 阶段2：正转偏移并记录零点
    else
    {
        // 位置控制正转
        owner->_trigger_position_control();
        owner->_send_trigger_command();

        // 检查是否到位（先归一化角度差再取绝对值）
        float angle_diff = owner->_ctx.data.current_trig_rad -
                          owner->_ctx.data.homing_forward_target;
        angle_diff = tri_booster_t::_normalize_angle(angle_diff);
        float position_error = std::abs(angle_diff);

        if (position_error < FORWARD_POSITION_THRESHOLD)
        {
            // 记录当前位置为零点
            owner->_ctx.data.trigger_zero_position = owner->_ctx.data.current_trig_rad;

            // 进入interim状态
            request_switch(&owner->_state_active._interim_state);
            return;
        }
    }
}

void tri_booster_t::fsm_active_t::state_homing_t::exit(owner *owner)
{
    // 确保目标位置被正确设置为当前位置
    owner->_ctx.data.target_trig_rad = owner->_ctx.data.current_trig_rad;
    owner->_ctx.data.target_trig_radps = 0.0f;
}
} // namespace pyro
