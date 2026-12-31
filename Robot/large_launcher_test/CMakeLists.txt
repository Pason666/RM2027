# =========================================================================
# 1. 显式定义当前编译的板子类型（发射测试为单板控制，无需区分GIMBAL/CHASSIS）
# =========================================================================
set(BOARD "CHASSIS_BOARD")

# =========================================================================
# 2. 声明 large_launcher_test 目标文件库（OBJECT库，仅编译目标文件不链接）
# =========================================================================
add_library(large_launcher_test OBJECT)

# 将 CMake 变量的值作为宏传递给 C/C++ 编译器代码
target_compile_definitions(large_launcher_test PRIVATE
        BOARD=${BOARD}
        GIMBAL_BOARD=1
        CHASSIS_BOARD=2
)

# ===================== 所有源文件 =====================
target_sources(large_launcher_test
        PRIVATE
        # === Application ===
        Application/pyro_booster_app.cpp
        Application/pyro_cybergear_app.cpp
        Application/pyro_gimbal_app.cpp

        # === Booster 模块 (三摩擦轮 + 拨弹盘) ===
        Booster/pyro_large_launcher.cpp
        Booster/fsm/pyro_active_state.cpp
        Booster/fsm/pyro_passive_state.cpp
        Booster/fsm/pyro_homing_state.cpp
        Booster/fsm/pyro_interim_state.cpp
        Booster/fsm/pyro_ready_state.cpp
        Booster/fsm/pyro_busy_state.cpp
        Booster/fsm/pyro_stall_state.cpp

        # === Gimbal 模块 (Pitch + Yaw 双轴云台) ===
        Gimbal/pyro_gimbal.cpp

        # === Communication 模块 (自瞄通信) ===
        Communication/pyro_autoaim_drv.cpp
        Communication/pyro_autoaim_com.cpp

        # === 顶层入口 ===
        pyro_mission_planer.cpp
        pyro_init_thread.cpp
)

# 头文件包含路径
target_include_directories(large_launcher_test
        PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/Booster
        ${CMAKE_CURRENT_SOURCE_DIR}/Gimbal
        ${CMAKE_CURRENT_SOURCE_DIR}/Application
        ${CMAKE_CURRENT_SOURCE_DIR}/Communication
        ${CMAKE_CURRENT_SOURCE_DIR}
)

# DR16 遥控器串口定义
target_compile_definitions(PYRo PUBLIC
        DR16_UART=PYRO_UART5
        VT03_UART=PYRO_UART1
        REFEREE_UART=PYRO_UART1
        AUTOAIM_UART=PYRO_UART7
        JCOM_DEBUG_PORT=PYRO_UART10
)

# ===================== 链接依赖库 =====================
target_link_libraries(large_launcher_test
        PUBLIC
        stm32cubemx
        dsppp_lib
        PYRo
)
