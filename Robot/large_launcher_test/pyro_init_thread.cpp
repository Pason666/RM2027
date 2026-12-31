#include "pyro_bsp_uart.h"
#include "pyro_can_drv.h"
#include "pyro_dr16_rc_drv.h"
#include "pyro_vt03_rc_drv.h"
#include "pyro_referee.h"
#include "pyro_dwt_drv.h"
#include "pyro_ins.h"

// JCOM任务
extern "C" void pyro_jcom_task(void *arg);

namespace pyro
{
extern "C"
{
    can_drv_t *can1_drv;
    can_drv_t *can2_drv;
    can_drv_t *can3_drv;
    ins_drv_t *ins_drv;

    void pyro_init_thread(void *argument)
    {
        dwt_drv_t::init(480); // Initialize DWT at 480 MHz

        // 单板控制: 仅初始化 CAN1 (云台) 和 CAN2 (发射机构)
        can1_drv = new can_drv_t(&hfdcan1);
        can2_drv = new can_drv_t(&hfdcan2);
        can3_drv = new can_drv_t(&hfdcan3);

        status_t can1_status = can1_drv->init();
        status_t can2_status = can2_drv->init();
        status_t can3_status = can3_drv->init();

        (void)can1_status;  // 避免未使用警告
        (void)can2_status;
        (void)can3_status;

        can1_drv->start(); // NOLINT
        can2_drv->start(); // NOLINT
        can3_drv->start();

        ins_drv = ins_drv_t::get_instance();
        ins_drv->init();

#ifdef DR16_UART
        dr16_drv_t::instance().start();
        dr16_drv_t::instance().enable();
        DR16_UART.reset(100000, UART_WORDLENGTH_9B, UART_STOPBITS_2,
                        UART_PARITY_EVEN);
        DR16_UART.enable_rx_dma();
#endif

#ifdef VT03_UART
        vt03_drv_t::instance().start();
        vt03_drv_t::instance().enable();
        VT03_UART.reset(921600, UART_WORDLENGTH_8B, UART_STOPBITS_1,
                        UART_PARITY_NONE);
        VT03_UART.enable_rx_dma();
        rc_drv_t::init_virtual_rc();
#endif

#ifdef REFEREE_UART
        REFEREE_UART.reset(115200, UART_WORDLENGTH_8B, UART_STOPBITS_1,
                           UART_PARITY_NONE);
        REFEREE_UART.enable_rx_dma();
        referee_drv_t::get_instance()->init();
#endif

#ifdef AUTOAIM_UART
        AUTOAIM_UART.reset(115200, UART_WORDLENGTH_8B, UART_STOPBITS_1,
                           UART_PARITY_NONE);
        AUTOAIM_UART.enable_rx_dma();
#endif

#ifdef JCOM_DEBUG_PORT
        // 初始化JCOM调试串口
        JCOM_DEBUG_PORT.reset(921600, UART_WORDLENGTH_8B, UART_STOPBITS_1,
                              UART_PARITY_NONE);
        JCOM_DEBUG_PORT.enable_rx_dma();

        // 创建JCOM任务
        xTaskCreate(pyro_jcom_task, "jcom", 512, nullptr,
                    configMAX_PRIORITIES - 2, nullptr);
#endif

        vTaskDelete(nullptr);
    }
}
} // namespace pyro
