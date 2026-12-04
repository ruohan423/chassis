#ifndef SENTRY_CHASSIS_CHASSIS_PORT_CONFIG_H
#define SENTRY_CHASSIS_CHASSIS_PORT_CONFIG_H

/* 底盘硬件适配（chassis_port）配置：换车、改接线、换电机或减速比时核对本文件。
 * 逻辑轮序与 RMCS 一致，固定为左前、左后、右后、右前；四个 ID 须属于同一四电机控制组。 */

/* 轮电机总线与接线。 */
#define CHASSIS_CAN_BUS                   2U      /* 电机总线，1 为 CAN1、2 为 CAN2 */
#define CHASSIS_MOTOR_COUNT               4U      /* 轮电机数量，四轮控制器固定为 4 */
#define CHASSIS_MOTOR_FIRST_ID            1U      /* 四电机控制组起始编号，当前为 1 */
#define CHASSIS_MOTOR_COMMAND_ID          0x200U  /* 四轮电流指令标准帧标识 */
#define CHASSIS_MOTOR_FEEDBACK_ID_BASE    0x201U  /* 首个电机反馈标准帧标识 */
#define CHASSIS_LF_MOTOR_ID               2U      /* 左前轮电机编号，须按接线核对 */
#define CHASSIS_LB_MOTOR_ID               3U      /* 左后轮电机编号，须按接线核对 */
#define CHASSIS_RB_MOTOR_ID               4U      /* 右后轮电机编号，须按接线核对 */
#define CHASSIS_RF_MOTOR_ID               1U      /* 右前轮电机编号，须按接线核对 */
#define CHASSIS_LF_MOTOR_DIRECTION        1.0f    /* 左前轮方向，取 +1 或 -1，同步作用于反馈和指令，待实车核对 */
#define CHASSIS_LB_MOTOR_DIRECTION        1.0f    /* 左后轮方向，取 +1 或 -1，同步作用于反馈和指令，待实车核对 */
#define CHASSIS_RB_MOTOR_DIRECTION        1.0f    /* 右后轮方向，取 +1 或 -1，同步作用于反馈和指令，待实车核对 */
#define CHASSIS_RF_MOTOR_DIRECTION        1.0f    /* 右前轮方向，取 +1 或 -1，同步作用于反馈和指令，待实车核对 */
#define CHASSIS_MOTOR_FEEDBACK_TIMEOUT_MS 40U     /* 反馈超时，单位 ms；任一轮离线时四轮零输出 */

/* 电机与电调规格：四个同型号、同减速比的 M3508 + C620。 */
#define CHASSIS_MOTOR_KA_NM_PER_A          0.0156f   /* 转子侧力矩常数，单位 Nm/A，不含减速比 */
#define CHASSIS_MOTOR_REDUCTION_RATIO      19.0f     /* 电机侧转速与轮侧转速之比，须按实际减速箱核对 */
#define CHASSIS_MOTOR_CURRENT_FULL_SCALE_A 20.0f     /* 协议满量程电流，单位 A */
#define CHASSIS_MOTOR_COMMAND_FULL_SCALE   16384.0f  /* 协议满量程原始指令 */
#define CHASSIS_MOTOR_CURRENT_LIMIT_A      20.0f     /* 单轮电流上限，单位 A，不大于协议满量程 */

/* 原始输出限幅，由允许电流除以协议满量程电流再乘指令满量程派生，不直接修改。 */
#define CHASSIS_MOTOR_OUTPUT_LIMIT (CHASSIS_MOTOR_CURRENT_LIMIT_A / CHASSIS_MOTOR_CURRENT_FULL_SCALE_A * CHASSIS_MOTOR_COMMAND_FULL_SCALE)
/* 每 Nm 轮侧力矩对应的原始指令，由力矩常数、减速比和协议刻度派生，不直接修改。 */
#define CHASSIS_MOTOR_RAW_PER_NM   (CHASSIS_MOTOR_COMMAND_FULL_SCALE / (CHASSIS_MOTOR_CURRENT_FULL_SCALE_A * CHASSIS_MOTOR_KA_NM_PER_A * CHASSIS_MOTOR_REDUCTION_RATIO))

/* 超级电容板硬件通信节奏。 */
#define CHASSIS_SUPERCAP_SEND_PERIOD_MS    30U       /* 电容指令转发周期，单位 ms，沿用旧工程 */

#endif
