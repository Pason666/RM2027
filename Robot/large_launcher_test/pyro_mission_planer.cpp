#include "pyro_core_def.h"
#include "pyro_core_config.h"
#include "FreeRTOS.h"
#include "task.h"

extern "C"
{
    extern void pyro_init_thread(void *argument);
    extern void large_launcher_init(void *argument);
    extern void gimbal_init(void *argument);
    extern void launcher_autoaim_init(void *argument);

    void start_mission_planer_task(void const *argument)
    {
        // 1. 硬件初始化 (CAN1, CAN2, DR16, INS, DWT)
        xTaskCreate(pyro_init_thread, "pyro_init_thread", 512, nullptr,
                    configMAX_PRIORITIES - 1, nullptr);

        // 等待硬件初始化完成
        vTaskDelay(10);

        // 2. 云台+发射机构模块初始化
        xTaskCreate(large_launcher_init, "large_launcher_init", 512, nullptr,
                    configMAX_PRIORITIES - 2, nullptr);

        // 启动云台（创建异步任务，增加栈空间）
        xTaskCreate(gimbal_init, "gimbal_init", 1024, nullptr,
                    configMAX_PRIORITIES - 3, nullptr);

        // 3. 启动自瞄通信
        xTaskCreate(launcher_autoaim_init, "launcher_autoaim_init", 512, nullptr,
                    configMAX_PRIORITIES - 4, nullptr);

        vTaskDelete(nullptr);
    }
}
