# 底盘控制模块（`chassis.h` / `chassis.c`）

本文说明 `chassis.h` 的对外接口与 `chassis.c` 的控制实现，包括模式与行为、坐标系约定、速度环与力矩优化、功率约束接入及异常处置。

> 状态（2026-12-08）：已按本文实现并编译通过，**尚未上板验证**。上车前需核对第 6 节待确认项。

## 1. 模块定位与控制链路

- **构型与轮序**：四轮 45° 对称布局全向轮，逻辑轮序固定为 `0:左前 / 1:左后 / 2:右后 / 3:右前`；实际电机 ID 与安装方向归一化在 `chassis_port` 处理。
- **算法来源**：移植自 RMCS-main 全向轮底盘（模式/目标解算、功率预算、QCP 力矩分配）。
- **单周期链路**：

```text
mode + command + feedback
  └─► resolve_target（模式表 → 航向基准门控 → 小陀螺卡死换向 → 行为表 → 平移限幅）
        └─► chassis_power_limit（功率预算与虚拟缓冲积分）
              └─► 正运动学（轮速 → 实测 vx/vy/wz）
                    └─► 平移/自转速度环 + 轮速纠偏环
                          └─► qcp_solve（摩擦菱形 + 功率二次约束力矩优化）
                                └─► 不限功率硬件保护（仅 UNLIMITED）→ chassis_port_send
```

## 2. 对外接口（`chassis.h`）

### 共享模式变量

- `extern volatile chassis_mode_t actChassis`：当前底盘模式，由遥控器任务唯一写入，上电初始为 `CHASSIS_FREE`；`s2=2` 急停锁存后须经遥控器复位流程退出，链路超时不锁存。

### 控制输入 `chassis_command_t`

由 `Chassis_Task` 每周期传入，`chassis_update` 仅在调用期间只读借用。遥控子模式只用 `stick_*`，`CHASSIS_AUTO` 只用 `nav_*`，两种来源不叠加。

| 字段 | 范围 / 单位 | 含义 |
|---|---|---|
| `stick_x` | `-1～1` | 摇杆 ch3，x 向，向前为正；坐标系随模式确定 |
| `stick_y` | `-1～1` | 摇杆 ch2，y 向，向左为正；坐标系同 `stick_x` |
| `stick_wz` | `-1～1` | 摇杆 ch1，自转，逆时针为正；仅自由控制使用 |
| `nav_online` | `bool` | 上位机导航链路在线，超时后由任务清零 |
| `nav_vx` / `nav_vy` | `m/s` | 上位机平移速度（导航世界系，x 向前、y 向左） |
| `nav_wz` | `rad/s` | 上位机自转角速度（逆时针为正），`chassis_spin=0` 时采用 |
| `nav_behavior` | `chassis_behavior_t` | 上位机指定的全自动子行为（`TRANSLATE` 或 `SPIN_FAST`），`nav_online` 为真时生效 |

### 接口函数

- `bool chassis_init(float period_s)`
  - `period_s` 为 `Chassis_Task` 实际控制周期（单位 s），用于换算电容转发分频周期、小陀螺卡死确认/冷却周期、变速小陀螺相位步长，并传给 `chassis_power_init()`。
  - 初始化 `vx/vy/wz`、4 路 `wheel_pid` 和 `follow_pid`（输出限幅 `±CHASSIS_MAX_ANGULAR_RAD_S`），调用 `reset_control()` 和 `chassis_port_init()`。失败返回 `false`，由任务延时后重试。
- `bool chassis_update(const chassis_command_t *command, uint32_t tick)`
  - 每个控制周期调用一次。下发失败时自动 `reset_control()` 并返回 `false`，由任务延时后重新初始化。

## 3. 坐标系约定

所有坐标系均为右手系：x 向前、y 向左，自转角速度 `wz` 俯视逆时针为正。

| 坐标系 | 定义 | 角度来源 | 使用场景 |
|---|---|---|---|
| 底盘系 | 固连车体，随底盘实时朝向转动 | 无旋转 | `DIRECT`（遥控自由控制） |
| 底盘世界系 | 姿态解算启动时刻的车体系（上电 yaw 为 0） | 本地 IMU 实时 yaw `ψ_IB` | 遥控器小陀螺 |
| 导航世界系 | 融合底盘 IMU、云台相对角与雷达观测的 W 系 | `world_heading` 融合航向 `ψ_WB` | `CHASSIS_AUTO`（导航全自动） |
| 云台系 | x 为云台正前方、y 向左 | 云台相对底盘 yaw 角 `gimbal_yaw_angle`（0～2π） | `GIMBAL_FOLLOW`（跟随云台） |

`chassis_port_feedback(tick, mode == CHASSIS_AUTO && command->nav_online, &feedback)` 自动把对应基准写入 `feedback.chassis_yaw`（单位 rad，范围 `[-π, π)`）：

- **世界系 → 底盘系**（每周期按实时 `chassis_yaw` 旋转）：
  ```text
  vx_底盘 =  cos(chassis_yaw)·vx_世界 + sin(chassis_yaw)·vy_世界
  vy_底盘 = -sin(chassis_yaw)·vx_世界 + cos(chassis_yaw)·vy_世界
  ```
- **云台系 → 底盘系**（`gimbal_yaw_angle` 为云台相对底盘的角，旋转方向与上式相反）：
  ```text
  vx_底盘 = cos(gimbal_yaw_angle)·vx_云台 - sin(gimbal_yaw_angle)·vy_云台
  vy_底盘 = sin(gimbal_yaw_angle)·vx_云台 + cos(gimbal_yaw_angle)·vy_云台
  ```

## 4. 模式与行为

模式（`chassis_mode_t`）由遥控器拨杆唯一决定，决定**功率约束**与**输入来源**；行为（`chassis_behavior_t`）只决定**平移坐标系**与**自转生成方式**。

### 模式表 `chassis_mode_t`

| 模式 | 拨杆 | 功率约束 | 映射行为 | 请求来源 | 平移坐标系 |
|---|---|---|---|---|---|
| `CHASSIS_STOP` | `s2=2` 或遥控超时 | 停机复位 | 提前退出，`reset_control` | — | — |
| `CHASSIS_FREE` | `s2=3, s1=1` | 限功率 | `DIRECT` | 摇杆 ch3/ch2/ch1 | 底盘系 |
| `CHASSIS_AUTO` | `s2=3, s1=2` | 限功率 | 在线取 `nav_behavior`，离线 `STOP` | 上位机 `0x1002` | 导航世界系（`ψ_WB`） |
| `CHASSIS_SPIN` | `s2=3, s1=3` | 限功率 | `SPIN_FAST` | 摇杆 ch3/ch2 | 底盘世界系（`ψ_IB`） |
| `CHASSIS_FREE_UNLIMITED` | `s2=1, s1=1` | 不限功率（仅硬件保护） | `DIRECT` | 摇杆 ch3/ch2/ch1 | 底盘系 |
| `CHASSIS_FOLLOW_UNLIMITED` | `s2=1, s1=2` | 不限功率（仅硬件保护） | `GIMBAL_FOLLOW` | 摇杆 ch3/ch2 | 云台系 |
| `CHASSIS_SPIN_UNLIMITED` | `s2=1, s1=3` | 不限功率（仅硬件保护） | `SPIN_FAST` | 摇杆 ch3/ch2 | 底盘世界系（`ψ_IB`） |

### 行为表 `chassis_behavior_t`

| 编号 | 行为 | 平移坐标系 | 自转生成方式 | 用到的请求 |
|---|---|---|---|---|
| 0 | `STOP` | — | `0` | — |
| 1 | `DIRECT` | 底盘系 | `request.wz` 限幅至 `±CHASSIS_MAX_ANGULAR_RAD_S` | `vx, vy, wz` |
| 2 | `TRANSLATE` | 世界系 | 同 `DIRECT`（全自动 `chassis_spin=0` 使用） | `vx, vy, wz` |
| 3 | `SPIN_SLOW` | 世界系 | `±0.3 × 上限`（2.4 rad/s），方向取 `spin_forward` | `vx, vy` |
| 4 | `SPIN_FAST` | 世界系 | `±0.6 × 上限`（4.8 rad/s），方向取 `spin_forward` | `vx, vy` |
| 5 | `SPIN_VARIABLE` | 世界系 | `(0.45 + 0.15·sin(φ)) × 上限`（2.4～4.8 rad/s，0.5 Hz），暂未接入模式 | `vx, vy` |
| 6 | `LAUNCH_RAMP` | 世界系 | `follow_pid` 对齐 `remainderf(target_yaw - chassis_yaw, 2π)` | `vx, vy, target_yaw` |
| 7 | `GIMBAL_FOLLOW` | 云台系 | `follow_pid` 对齐 `gimbal_yaw_offset + gimbal_yaw_angle`（折算至 `[-π, π]`） | `vx, vy` |

所有行为解算完成后统一对 `(target->vx, target->vy)` 做合速度限幅：模长超过 `CHASSIS_MAX_TRANSLATION_MPS`（2.2 m/s）时等比例缩放保持方向。

### 航向基准门控

编号 2～6 均依赖 `chassis_yaw`。在 `resolve_target` 中：

- 若 `!feedback->imu_valid`，或处于 `CHASSIS_AUTO` 且 `!feedback->heading_aligned`，强制降级为 `CHASSIS_BEHAVIOR_STOP`（零速度目标，不复位控制器）；基准恢复后自动继续。
- `DIRECT` 和 `GIMBAL_FOLLOW` 不依赖世界航向，不受该门控影响。

### 小陀螺卡死换向（`update_spin_watchdog`）

在 `resolve_target` 确定行为之后、行为表使用 `spin_forward` 之前每周期执行：

- 仅对 `SPIN_SLOW` / `SPIN_FAST` / `SPIN_VARIABLE` 生效（变速按中心比例 `0.45` 判定）。
- 当 `feedback->imu_valid` 为真且 `|yaw_rate| < 0.2 × 目标自转角速度` 持续 `0.3 s`（`CHASSIS_SPIN_STUCK_CONFIRM_S`），翻转 `spin_forward` 并进入 `1.0 s` 冷却期（`CHASSIS_SPIN_REVERSE_COOLDOWN_S`）。
- 冷却期内或 `imu_valid` 为假时不累计计数；非小陀螺行为时清零计数。

## 5. 控制实现细节（`chassis.c`）

### 工作区存储

`chassis_update` 仅由 `Chassis_Task` 单任务调用，`feedback`、`wheel_speed`、`wheel_torque`、`power_coeffs`、`qcp_workspace`、`target` 均声明为函数内 `static`，避免占用任务栈，但该函数不可重入。

### 电容指令转发

按 `CHASSIS_SUPERCAP_SEND_PERIOD_MS` 换算的控制周期数分频调用 `chassis_port_supercap()`：
- 裁判在线时转发 `power_limit_w` 与 `buffer_energy_j`；
- 裁判离线时上限按 `CHASSIS_POWER_OFFLINE_LIMIT_W`、缓冲能量按 `0` 转发；
- `enable_dcdc` 由 `feedback.supercap_enabled`（电容在线且无错）决定，不依赖裁判。

### 停机与复位（`reset_control`）

触发条件：
1. `mode == CHASSIS_STOP`；
2. 任一轮电机反馈超时离线（四轮共同解算整车速度，单轮离线估计失效）；
3. `resolve_target` 产生非有限速度目标（NaN/Inf）；
4. `chassis_port_send()` 返回 `false`。

动作：复位 `vx/vy/wz/follow` 及 4 路 `wheel_pid`，清零卡死/冷却计数，调用 `chassis_power_reset()`，并通过 `chassis_port_send(zero_output)` 下发四轮零指令；保持 `spin_forward` 不变。

### 运动学与三环控制

公共几何常量：
- `VELOCITY_SCALE = -√2/4 · R`（`R = CHASSIS_WHEEL_RADIUS_M`）
- `SPIN_LEVER = rx + ry`（45° 对称布局自转等效力臂）

1. **正运动学**：由四轮实测角速度 `wheel_speed[0..3]` 解算底盘系实测速度 `measured_vx / measured_vy / measured_wz`。
2. **平移与自转速度环**：`vx_pid / vy_pid` 输出乘 `VELOCITY_SCALE · m` 得 `torque_x / torque_y`，合成幅值 `translation_torque` 及左前/左后单位方向分量 `lf_ratio / lb_ratio`（右后/右前与之反号）；`wz_pid` 输出乘 `VELOCITY_SCALE · (J / SPIN_LEVER)` 得 `spin_torque`。
3. **轮速纠偏环**：以实测整车速度反解的理想轮速为参考，经 `wheel_pid[i]` 输出单轮纠偏力矩 `wheel_torque[i]`，仅修正各轮相对整车运动的打滑/偏差。

### QCP 功率与摩擦优化及硬件保护

1. 调用 `chassis_power_limit(power_unlimited, !power_unlimited, ...)` 获取本周期可用功率 `power_limit_w`（受限模式自动请求 `boost`）。
2. 单轮静摩擦上限 `friction_torque = μ·m·g·R / 4`；按功率模型 `k1·Στ² + Στ·ω + k2·Σω² - P_no_load <= power_limit_w` 构造二次约束系数 `power_coeffs[0..5]`，调用 `qcp_solve()` 在可行域内最大化平移与自转力矩幅值 `(solved.x, solved.y)`。
3. 合成四轮力矩并乘 `CHASSIS_MOTOR_RAW_PER_NM` 转为电调电流指令。
4. `power_unlimited` 为真时，调用 `chassis_power_protect()` 按四轮最高电机温度压低电流上限，超限时四轮等比例缩小以保持合力方向。

## 6. 参数配置与关联文档

- 整车机械、限幅、小陀螺与 PID 参数：`chassis_config.h`
- 电机轮序、方向与电流换算：`chassis_port_config.h`、`chassis_port.h`
- 功率模型、虚拟缓冲与超电策略：`chassis_power_config.h`、`chassis_power.h`、[supercap_power.md](supercap_power.md)
- 上位机 `0x1002` 控制帧协议：[UART_COMMUN_USAGE.md](../commun/UART_COMMUN_USAGE.md)、[COMMUN_PROTOCOL.md](../commun/COMMUN_PROTOCOL.md)
- 导航世界系 `W` 对齐方案：根目录 `world_heading_chassis.md`

## 7. 上车前待确认与未接线项

1. **IMU yaw 方向**：俯视逆时针转动底盘时 `chassis_yaw` 必须增大，反向会导致世界系平移镜像及朝向环正反馈。
2. **IMU 有效性与超时**：`imu_valid` 无效时世界系行为（含遥控小陀螺）会降级为 `STOP`；目前 `imu_valid` 不含看门狗超时判断，若 `INS_Task` 卡死可能停留在旧航向。
3. **参数标定**：`CHASSIS_MASS_KG`、`CHASSIS_INERTIA_KGM2`、`CHASSIS_FRICTION_COEFFICIENT`、快速/变速小陀螺转速及功率模型系数均待实车标定。
4. **未接线项**：`gimbal_yaw_offset` 恒为 `0`；`SPIN_VARIABLE` 与 `LAUNCH_RAMP` 当前无模式选用。
