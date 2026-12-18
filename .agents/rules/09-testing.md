---
trigger: model_decision
description: Apply when building firmware, designing or running host simulations and regression tests, verifying changes, or auditing stack/RAM/Flash baselines.
---

# 09 · 构建、静态检查、回归测试矩阵与性能基线

## 1. 修改完成前基础核对（MUST）

每次代码修改后至少执行目标构建与 `git diff --check`，并逐项核对：

1. 新增 `.c`/`.h` 是否正确加入 `CMakeLists.txt`（源文件清单与 include 目录）。
2. 除 `05-freertos.md` 允许的任务/ISR 临界区特例外，是否残留绕过 RTOS 抽象层的原生内核 API 调用。
3. 是否残留无用函数、无用宏、无用状态变量、临时调试代码或无影响的空壳判断。
4. 精简与重构是否保持既有正常流程、异常处置、恢复条件、安全默认与关键检查。
5. 任务入口是否直观展示主流程；信号量等待超时与链路超时是否语义分离。
6. 输入校验、缓冲区边界、外设错误恢复（含 UART TX/RX 分离）、链路超时与执行器反馈超时保护是否完整。
7. 模块依赖是否仍单向向下，算法模块是否保持无全局、无任务、无外设依赖。

## 2. 本工程验证命令

- **目标交叉编译（E3）**：`cmake --build build/Debug`
- **格式与空白检查**：`git diff --check`
- **全量 Host 回归（E2，含 ASan/UBSan）**：`python3 -I tests/host/run_regression.py`
- **已知未修复风险探针**：`python3 -I tests/host/run_regression.py --probes`（失败表示已知缺口仍存在，不可把探针失败当通过）

## 3. 回归测试矩阵（按改动模块选择验证集）

修改任一模块时，除自身单测外，`MUST` 运行受影响链路对应的回归集合：

| 修改范围 | 必跑 Host 回归（E2） | 构建/产物（E3） | 上板实测项（E4，未测须标注） |
|---|---|---|---|
| **底盘控制 / 功率 / 运动学** | `chassis_regression.py`、`chassis_motion_regression.py`、`chassis_hold_regression.py`、`supercap_regression.py` | 编译 + `.su`/`.map` | 实车功率上限、温升、急停与断链零输出 |
| **IMU / BMI088 / VQF / 校准 / 世界航向** | `imu_sim_regression.py`、`imu_regression.py`、`calib_regression.py` | 编译 + `.su`/`.map` | SPI1 波形、DRDY 相位、恒温校准、长时间小陀螺航向漂移 |
| **UART / 遥控 / 裁判 / 上位机通信** | `uart_regression.py`、`serial_links_regression.py` | 编译 + 确认 DMA 缓冲在主 RAM | 正常/多帧/半帧/DMA 环绕、分别注入 RX 线路错与 TX DMA 错、链路超时恢复 |
| **CAN / 电机 / 电容通信** | `can_regression.py`、`can_devices_regression.py`、`supercap_regression.py` | 编译 + `.map` | CAN1/CAN2 掉帧、电机离线零输出、电容指令与保护边界 |
| **看门狗 / 健康监督** | `health_regression.py` | 编译 + `hal_conf.h` 核对 | 心跳卡死注入、IWDG 触发与复位恢复、安全态输出 |

## 4. 性能与资源基线（SHOULD）

涉及算法优化、新增缓冲区、调整任务栈或改动高频控制环时，须对比并记录基线变化：
- **静态占用（E3）**：链接器输出的 `RAM` / `CCMRAM` / `FLASH` 字节数及增量；查 `.map` 确认 DMA 缓冲区地址落在主 SRAM（`0x20000000` 段）。
- **栈峰值（E3/E4）**：查 `build/Debug/**/*.su` 单函数/调用链静态栈占用；上板后核对任务高水位（`uxTaskGetStackHighWaterMark` 或调试器）。
- **实时性（E4）**：高频任务周期抖动、单拍执行耗时（DWT）及是否发生控制周期超期；未实测时明确标为 `E0`（未验证）。
