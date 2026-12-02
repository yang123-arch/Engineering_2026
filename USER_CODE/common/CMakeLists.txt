add_library(common STATIC)

target_sources(common
PRIVATE
    arm_feedforward.c
    rnea.c
    chirp.c
    controller.c
    CRC8_CRC16.c
    Function.c
    Inertia_scheduling.c
    kalman_filter.c
    PID.c
    polynomial_fitting.c
    QuaternionEKF.c
    RingBuffer.c
    Stribeck.c
    Trajectory_occurs.c
    user_lib.c
PUBLIC
    FILE_SET HEADERS
    BASE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    FILES
        arm_feedforward.h
        rnea.h
        chirp.h
        controller.h
        CRC8_CRC16.h
        Function.h
        Inertia_scheduling.h
        kalman_filter.h
        PID.h
        control_units.h
        polynomial_fitting.h
        QuaternionEKF.h
        RingBuffer.h
        Stribeck.h
        Trajectory_occurs.h
        user_lib.h
        Vofa.h
)

# controller.h / PID.c 依赖 DWT.h（hal）；其余继承 CubeMX / DSP
target_link_libraries(common PUBLIC
    stm32cubemx
    CMSISDSP
    hal
)

# hal/*.c 依赖 common 头文件（如 Vofa.h），在此回链形成静态库环（CMake 允许）
target_link_libraries(hal PRIVATE common)

target_include_directories(common PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

# 静态重力 RNEA 计算量大，Debug 构建下单独开启 -O2 避免占用过多 1 kHz 周期预算
set_source_files_properties(rnea.c PROPERTIES
    COMPILE_OPTIONS "$<$<OR:$<CONFIG:Debug>,$<CONFIG:>>:-O2>"
)
