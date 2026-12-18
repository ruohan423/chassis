cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME sentry_chassis)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        user/module/bmi088/bmi088_driver.c
        user/module/bmi088/bmi088_driver.h
        user/module/bmi088/bmi088_middleware.c
        user/module/bmi088/bmi088_middleware.h
        user/module/bmi088/bmi088_reg.h
        user/algorithm/vqf/vqf.c
        user/algorithm/vqf/vqf.h
        user/control/imu/bias_config.h
        user/calib/calib_config.h
        user/calib/imu_calib/imu_calib_config.h
        user/calib/imu_calib/calibration.c
        user/calib/imu_calib/calibration.h
        user/calib/imu_calib/calibration_session.c
        user/calib/imu_calib/calibration_session.h
        user/calib/imu_calib/calib_task.c
        user/calib/imu_calib/calib_task.h
        user/calib/imu_thermal/imu_thermal_id.c
        user/calib/imu_thermal/imu_thermal_id.h
        user/calib/imu_thermal/thermal_id_task.c
        user/calib/imu_thermal/thermal_id_task.h
        user/algorithm/pid/pid.c
        user/algorithm/pid/pid.h
        user/control/imu/ins_drdy.c
        user/control/imu/ins_drdy.h
        user/task/ins_task/ins_task.c
        user/module/remote/remote.c
        user/module/remote/remote.h
        user/control/uart/user_uart.c
        user/control/uart/user_uart.h
        user/task/remote_task/remote_task.c
        user/task/judge_task/judge_task.c
        user/task/judge_task/judge_task.h
        user/module/dwt/user_dwt.c
        user/module/dwt/user_dwt.h
        user/module/motor/motor.c
        user/module/motor/motor.h
        user/module/watchdog/watchdog.c
        user/module/watchdog/watchdog.h
        user/control/watchdog/watchdog_control.c
        user/control/watchdog/watchdog_control.h
        user/task/watch_task/watch_task.c
        user/task/watch_task/watch_task.h
        user/module/buzzer/buzzer.c
        user/module/buzzer/buzzer.h
        user/module/led/board_led.c
        user/module/led/board_led.h
        user/control/can/user_can.c
        user/control/can/user_can.h
        user/task/chassis_task/chassis_task.c
        user/algorithm/ramp/ramp.c
        user/algorithm/ramp/ramp.h
        user/module/judge/judge.c
        user/module/judge/judge.h
        user/module/supercapacitor/super_capacitor.c
        user/module/supercapacitor/super_capacitor.h
        user/control/heater/heater.c
        user/control/heater/heater.h
        user/algorithm/rls/rls.c
        user/algorithm/rls/rls.h
        user/algorithm/qcp/qcp_solver.c
        user/algorithm/qcp/qcp_solver.h
        user/algorithm/angle/angle.c
        user/algorithm/angle/angle.h
        user/control/chassis/chassis.c
        user/control/chassis/chassis.h
        user/control/chassis/chassis_config.h
        user/control/chassis/chassis_port.c
        user/control/chassis/chassis_port.h
        user/control/chassis/chassis_port_config.h
        user/control/chassis/chassis_power.c
        user/control/chassis/chassis_power.h
        user/control/chassis/chassis_power_config.h
        user/calib/power_id/chassis_power_id.c
        user/calib/power_id/chassis_power_id.h
        user/calib/power_id/power_id_task.c
        user/calib/power_id/power_id_task.h
        user/control/heading/world_heading.c
        user/control/heading/world_heading.h
        user/control/heading/world_heading_config.h
        user/task/remote_task/remote_task.h
        user/task/ins_task/ins_task.h
        user/task/chassis_task/chassis_task.h
        user/control/commun/uart_commun.c
        user/control/commun/uart_commun.h
        user/control/commun/can_commun.c
        user/control/commun/can_commun.h
        user/task/commun_task/uartcom_task.c
        user/task/commun_task/uartcom_task.h
        user/task/commun_task/cancom_task.c
        user/task/commun_task/cancom_task.h
)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Locate official ARM CMSIS-DSP (prefer project-local copy, fall back to STM32Cube FW_F4 repository)
if(NOT DEFINED CMSIS_DSP_DIR)
    if(EXISTS "${CMAKE_SOURCE_DIR}/Middlewares/Third_Party/CMSIS-DSP/Include/arm_math.h")
        set(CMSIS_DSP_DIR "${CMAKE_SOURCE_DIR}/Middlewares/Third_Party/CMSIS-DSP")
    elseif(EXISTS "$ENV{HOME}/STM32Cube/Repository/STM32Cube_FW_F4_V1.28.3/Drivers/CMSIS/DSP/Include/arm_math.h")
        set(CMSIS_DSP_DIR "$ENV{HOME}/STM32Cube/Repository/STM32Cube_FW_F4_V1.28.3/Drivers/CMSIS/DSP")
    else()
        message(FATAL_ERROR "CMSIS-DSP not found. Copy STM32Cube_FW_F4/Drivers/CMSIS/DSP to Middlewares/Third_Party/CMSIS-DSP or pass -DCMSIS_DSP_DIR=...")
    endif()
endif()

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_SOURCE_DIR}/user/module/bmi088/bmi088_driver.c
        ${CMAKE_SOURCE_DIR}/user/module/bmi088/bmi088_middleware.c
        ${CMAKE_SOURCE_DIR}/user/algorithm/vqf/vqf.c
        ${CMAKE_SOURCE_DIR}/user/calib/imu_calib/calibration.c
        ${CMAKE_SOURCE_DIR}/user/calib/imu_calib/calibration_session.c
        ${CMAKE_SOURCE_DIR}/user/algorithm/pid/pid.c
        ${CMAKE_SOURCE_DIR}/user/calib/imu_calib/calib_task.c
        ${CMAKE_SOURCE_DIR}/user/module/remote/remote.c
        ${CMAKE_SOURCE_DIR}/user/control/uart/user_uart.c
        ${CMAKE_SOURCE_DIR}/user/module/dwt/user_dwt.c
        ${CMSIS_DSP_DIR}/Source/FilteringFunctions/arm_biquad_cascade_df2T_f64.c
        ${CMSIS_DSP_DIR}/Source/FastMathFunctions/arm_atan2_f32.c
        ${CMSIS_DSP_DIR}/Source/QuaternionMathFunctions/arm_quaternion_product_single_f32.c
        ${CMSIS_DSP_DIR}/Source/QuaternionMathFunctions/arm_quaternion_normalize_f32.c
        ${CMSIS_DSP_DIR}/Source/MatrixFunctions/arm_mat_init_f32.c
        ${CMSIS_DSP_DIR}/Source/MatrixFunctions/arm_mat_mult_f32.c
        ${CMSIS_DSP_DIR}/Source/MatrixFunctions/arm_mat_trans_f32.c
        ${CMSIS_DSP_DIR}/Source/BasicMathFunctions/arm_dot_prod_f32.c
        ${CMSIS_DSP_DIR}/Source/BasicMathFunctions/arm_abs_f32.c
        ${CMSIS_DSP_DIR}/Source/BasicMathFunctions/arm_scale_f32.c
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_SOURCE_DIR}/user
        ${CMAKE_SOURCE_DIR}/user/control/commun
        ${CMAKE_SOURCE_DIR}/user/task/commun_task
        ${CMAKE_SOURCE_DIR}/user/calib
        ${CMAKE_SOURCE_DIR}/user/calib/imu_calib
        ${CMAKE_SOURCE_DIR}/user/calib/imu_thermal
        ${CMAKE_SOURCE_DIR}/user/algorithm/pid
        ${CMAKE_SOURCE_DIR}/user/algorithm/vqf
        ${CMAKE_SOURCE_DIR}/user/module/bmi088
        ${CMAKE_SOURCE_DIR}/user/module/motor
        ${CMAKE_SOURCE_DIR}/user/module/remote
        ${CMAKE_SOURCE_DIR}/user/control/uart
        ${CMAKE_SOURCE_DIR}/user/module/dwt
        ${CMAKE_SOURCE_DIR}/user/module/watchdog
        ${CMAKE_SOURCE_DIR}/user/control/watchdog
        ${CMAKE_SOURCE_DIR}/user/module/buzzer
        ${CMAKE_SOURCE_DIR}/user/module/led
        ${CMAKE_SOURCE_DIR}/user/control/can
        ${CMAKE_SOURCE_DIR}/user/task
        ${CMAKE_SOURCE_DIR}/user/task/chassis_task
        ${CMAKE_SOURCE_DIR}/user/task/ins_task
        ${CMAKE_SOURCE_DIR}/user/task/judge_task
        ${CMAKE_SOURCE_DIR}/user/task/remote_task
        ${CMAKE_SOURCE_DIR}/user/task/watch_task
        ${CMAKE_SOURCE_DIR}/user/task/test
        ${CMAKE_SOURCE_DIR}/user/test
        ${CMAKE_SOURCE_DIR}/user/control/chassis
        ${CMAKE_SOURCE_DIR}/user/calib/power_id
        ${CMAKE_SOURCE_DIR}/user/control/heading
        ${CMAKE_SOURCE_DIR}/user/control/heater
        ${CMAKE_SOURCE_DIR}/user/control/imu
        ${CMAKE_SOURCE_DIR}/user/algorithm/ramp
        ${CMAKE_SOURCE_DIR}/user/algorithm/rls
        ${CMAKE_SOURCE_DIR}/user/algorithm/qcp
        ${CMAKE_SOURCE_DIR}/user/algorithm/angle
        ${CMAKE_SOURCE_DIR}/user/module/judge
        ${CMAKE_SOURCE_DIR}/user/module/supercapacitor
        ${CMSIS_DSP_DIR}/Include
        ${CMSIS_DSP_DIR}/PrivateInclude
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        ARM_MATH_CM4
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
