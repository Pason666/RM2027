#include "pyro_dwt_drv.h"
#include "pyro_large_launcher.h"
#include "large_launcher_config.h"

extern uint32_t g_fsm_state;

namespace pyro
{
void tri_booster_t::fsm_active_t::state_interim_t::enter(owner *owner)
{
    g_fsm_state = 2;  // INTERIM

    _ready_wait_start_time  = dwt_drv_t::get_timeline_ms();
    _fric_ready_start_time  = 0.0f;
    owner->_ctx.data.fric_err = false;

    // 在进入interim时同步fire_count，避免在ready时丢失
    owner->_ctx.data.internal_fire_count = owner->_ctx.cmd->fire_count;
}

void tri_booster_t::fsm_active_t::state_interim_t::execute(owner *owner)
{
    constexpr float FRIC_READY_TIMEOUT_MS = 1000.0f;
    constexpr float FRIC_SWITCH_BUFFER_MS = 50.0f;
    const float now_ms = dwt_drv_t::get_timeline_ms();

    // 摩擦轮转速判断 - 由配置开关控制
    bool fric_ready;
    if (FRIC_SPEED_CHECK_ENABLE)
    {
        // 检测三个摩擦轮是否达标
        fric_ready = abs(owner->_ctx.data.current_fric_mps[0] -
                        owner->_ctx.data.target_fric_mps[0]) < 1.0f &&
                     abs(owner->_ctx.data.current_fric_mps[1] -
                        owner->_ctx.data.target_fric_mps[1]) < 1.0f &&
                     abs(owner->_ctx.data.current_fric_mps[2] -
                        owner->_ctx.data.target_fric_mps[2]) < 1.0f;
    }
    else
    {
        // 跳过检测，直接认为达标
        fric_ready = true;
    }

    if (fric_ready)
    {
        if (_fric_ready_start_time == 0.0f)
        {
            _fric_ready_start_time = now_ms;
        }
        else if (now_ms - _fric_ready_start_time >= FRIC_SWITCH_BUFFER_MS)
        {
            request_switch(&owner->_state_active._ready_state);
        }
    }
    else
    {
        _fric_ready_start_time = 0.0f;
    }

    if (owner->_ctx.cmd->fric_on)
    {
        const float elapsed_time = now_ms - _ready_wait_start_time;
        if (elapsed_time >= FRIC_READY_TIMEOUT_MS)
        {
            owner->_ctx.data.fric_err = true;
        }
    }
    else
    {
        _ready_wait_start_time  = dwt_drv_t::get_timeline_ms();
        owner->_ctx.data.fric_err = false;
    }

    // 防抖处理：如果位置误差很小，直接输出0扭矩，避免抖动
    float error = owner->_ctx.data.target_trig_rad - owner->_ctx.data.current_trig_rad;
    error = tri_booster_t::_normalize_angle(error);

    if (std::abs(error) < 0.03f)  // 死区 0.03 rad (约1.7度)
    {
        owner->_ctx.data.target_trig_radps = 0.0f;  // 清零目标速度
        owner->_ctx.data.out_trig_torque = 0.0f;
        owner->_send_trigger_command();
    }
    else
    {
        owner->_trigger_position_control();
        owner->_send_trigger_command();
    }
}

void tri_booster_t::fsm_active_t::state_interim_t::exit(owner *owner)
{
}
} // namespace pyro
