#ifndef SENTRY_CHASSIS_CALIB_CONFIG_H
#define SENTRY_CHASSIS_CALIB_CONFIG_H

/* ============================================================================
 * 哨兵底盘离线标定总控开关（唯一配置入口，正式比赛全部保持 0U）
 *
 * 架构约定：
 * - CubeMX（Core/Src/freertos.c）仅配置正式版常驻任务；
 * - 所有离线标定均在 user/calib/ 内以独立线程动态创建/退出，不入侵正式控制逻辑，
 *   且通过只读快照复用正式采集/解码/温控链路，避免重复实现驱动；
 * - 全部开关均为 0U 时，CCMRAM 占用严格为 0 B，且不创建任何标定线程。
 * ============================================================================ */

/* 1. 上电恒温点 IMU 静止零偏校准（user/calib/imu_calib/calib_task.c）
 *    0U：正式默认，直接加载 bias_config.h 固定零偏；
 *    1U：启动时动态创建 Calib_Task 预热并静态采集，完成后自动退出并交接结果。 */
#ifndef CAL_ON_STARTUP
#define CAL_ON_STARTUP                 0U
#endif

/* 静止校准模式下是否先执行加速度计机械自检（仅 CAL_ON_STARTUP != 0U 时生效）。 */
#ifndef CAL_ACCEL_SELFTEST_ENABLE
#define CAL_ACCEL_SELFTEST_ENABLE      1U
#endif

/* 2. 底盘功率模型离线辨识（user/calib/power_id/power_id_task.c）
 *    0U：正式默认，不创建 PowerId_Task，0 B CCMRAM；
 *    1U：动态创建 500 Hz 独立录制任务，64 KiB CCMRAM 录制后经 EmberProbe 导出。 */
#ifndef CHASSIS_POWER_ID_ENABLE
#define CHASSIS_POWER_ID_ENABLE        0U
#endif

/* 功率录制默认窗口聚合周期数（1..250，单位 2 ms 控制拍；运行时可经 SWD 改写）：
 * 1 = 500 Hz / 3.2 s（摸清 0x052 帧率与延迟），5 = 100 Hz / 16.0 s（长时全工况）。 */
#ifndef CHASSIS_POWER_ID_DECIMATION
#define CHASSIS_POWER_ID_DECIMATION    1U
#endif

/* 3. IMU 宽温区温漂离线辨识（user/calib/imu_thermal/thermal_id_task.c）
 *    0U：正式默认，不创建 ThermalId_Task，0 B CCMRAM；
 *    1U：动态创建 200 Hz 独立录制任务，64 KiB CCMRAM 录制升/降温全程经 EmberProbe 导出。 */
#ifndef IMU_THERMAL_ID_ENABLE
#define IMU_THERMAL_ID_ENABLE          0U
#endif

/* 温漂录制默认盒式聚合窗口长度（100..10000 ms；默认 1000 ms × 1400 帧 ≈ 23.3 min）。 */
#ifndef IMU_THERMAL_ID_WINDOW_MS
#define IMU_THERMAL_ID_WINDOW_MS       1000U
#endif

#if (CHASSIS_POWER_ID_ENABLE != 0U) && (IMU_THERMAL_ID_ENABLE != 0U)
#error "CHASSIS_POWER_ID_ENABLE 与 IMU_THERMAL_ID_ENABLE 共用 64 KiB CCMRAM，不可同时开启"
#endif

#endif
