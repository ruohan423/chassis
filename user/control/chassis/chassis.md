# 底盘控制模块（`chassis.h` / `chassis.c`）

本文说明 `chassis.h` 的对外接口与 `chassis.c` 的控制实现，包括模式与行为、坐标系约定、速度环与力矩优化、功率约束接入及异常处置。

> 状态（2026-12-12）：新增四轮位置驻车 `HOLD`，`STOP` 行为改为零目标、零 PID 输出；**尚未上板验证**。驻车增益、实际停车响应与发热须单独验收。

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
| `remote_lost` | `bool` | Remote_Task 发布失联状态，Chassis_Task 同摇杆一起取快照；为真时行为覆盖为 HOLD，不覆盖 CHASSIS_STOP |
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
| 导航世界系 | 由雷达观测与云台相对角直接合成的 W 系（不融合底盘 IMU） | `world_heading` 合成航向 `ψ_WB` | `CHASSIS_AUTO`（导航全自动） |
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

模式（`chassis_mode_t`）只由遥控器拨杆决定**功率约束**与**输入来源**；行为（`chassis_behavior_t`）决定**平移坐标系**、**自转生成方式**以及**零输出/位置驻车**。仅新增末尾的 `CHASSIS_BEHAVIOR_HOLD`，不新增驻车模式，原模式与行为编号不变。

### 模式表 `chassis_mode_t`

| 模式 | 拨杆 | 功率约束 | 映射行为 | 请求来源 | 平移坐标系 |
|---|---|---|---|---|---|
| `CHASSIS_STOP` | `s2=2` | 停机复位 | 提前退出，`reset_control`，四轮零电流指令 | — | — |
| `CHASSIS_FREE` | `s2=3, s1=1` | 限功率 | `DIRECT` / 自动驻车 `HOLD` | 摇杆 ch3/ch2/ch1 | 底盘系 |
| `CHASSIS_AUTO` | `s2=3, s1=2` | 限功率 | 在线取 `nav_behavior`，离线 `STOP` | 上位机 `0x1002` | 导航世界系（`ψ_WB`） |
| `CHASSIS_SPIN` | `s2=3, s1=3` | 限功率 | `SPIN_FAST` | 摇杆 ch3/ch2 | 底盘世界系（`ψ_IB`） |
| `CHASSIS_FREE_UNLIMITED` | `s2=1, s1=1` | 不限功率（仅硬件保护） | `DIRECT` / 自动驻车 `HOLD` | 摇杆 ch3/ch2/ch1 | 底盘系 |
| `CHASSIS_FOLLOW_UNLIMITED` | `s2=1, s1=2` | 不限功率（仅硬件保护） | `SPIN_VARIABLE` | 摇杆 ch3/ch2 | 底盘世界系（`ψ_IB`） |
| `CHASSIS_SPIN_UNLIMITED` | `s2=1, s1=3` | 不限功率（仅硬件保护） | `SPIN_FAST` | 摇杆 ch3/ch2 | 底盘世界系（`ψ_IB`） |

### 行为表 `chassis_behavior_t`

| 编号 | 行为 | 平移坐标系 | 自转生成方式 | 用到的请求 |
|---|---|---|---|---|
| 0 | `STOP` | — | 零目标，清 PID 状态，四轮零电流指令 | — |
| 1 | `DIRECT` | 底盘系 | `request.wz` 限幅至 `±CHASSIS_MAX_ANGULAR_RAD_S` | `vx, vy, wz` |
| 2 | `TRANSLATE` | 世界系 | 同 `DIRECT`（全自动 `chassis_spin=0` 使用） | `vx, vy, wz` |
| 3 | `SPIN_SLOW` | 世界系 | `±0.3 × 上限`（2.4 rad/s），方向取 `spin_forward` | `vx, vy` |
| 4 | `SPIN_FAST` | 世界系 | `±1.0 × 上限`（12 rad/s），方向取 `spin_forward` | `vx, vy` |
| 5 | `SPIN_VARIABLE` | 世界系 | `(0.45 + 0.15·sin(φ)) × 上限`（3.6～7.2 rad/s，0.5 Hz），原跟随档使用 | `vx, vy` |
| 6 | `LAUNCH_RAMP` | 世界系 | `follow_pid` 对齐 `remainderf(target_yaw - chassis_yaw, 2π)` | `vx, vy, target_yaw` |
| 7 | `GIMBAL_FOLLOW` | 云台系 | `follow_pid` 对齐 `gimbal_yaw_offset + gimbal_yaw_angle`（折算至 `[-π, π]`） | `vx, vy` |
| 8 | `HOLD` | 四轮位置 | 固定进入时的轮位置，位置比例环 → 轮速 PID | 忽略摇杆与导航速度 |

### 四轮位置驻车

- 只有四轮反馈均在线且编码器单圈值在 0～8191 内才进入 `HOLD`；第一次记录四轮位置，连续驻车不刷新目标。单圈值非法只使驻车回退零输出，不改变原正常运动反馈解码流程。不依赖 IMU、导航或云台在线。
- 位置来自已有 `RM3508_TypeDef.Angle`，在原电机反馈临界区中与轮速、在线状态一起采样；没有新增原始反馈副本。位置按安装方向归一化，单位为转子编码器计数，每转 8192。
- 差值按 `int16_t r` 的 `2^29` 计数周期处理累计圈数回绕，再除以减速比换算轮侧角度。`hold_pid` 通过 `pid_calculator_calculate_rate` 以实测轮速 `speed_rad_s` 做阻尼 D 项生成轮侧目标角速度（限幅到 `CHASSIS_HOLD_SPEED_RAD_S`），再由 `wheel_pid` 输出轮侧力矩；驻车期间不运行整车速度环和小陀螺控制。
- **自由模式自动驻车**（`CHASSIS_AUTO_HOLD_ENABLE` 控制，统一在 `resolve_target` 内仅对不限功率直控 `CHASSIS_FREE_UNLIMITED` 生效，限制功率直控 `CHASSIS_FREE`、`CHASSIS_AUTO` 与小陀螺模式均不自动驻车）：当摇杆归零且实测车速满足 `|vx| < CHASSIS_AUTO_HOLD_VX_MPS`、`|vy| < CHASSIS_AUTO_HOLD_VY_MPS`、`|wz| < CHASSIS_AUTO_HOLD_WZ_RAD_S` 且编码器单圈有效持续 `CHASSIS_AUTO_HOLD_CONFIRM_S` 后切入 `HOLD`；进入后滞回锁轮不受外力推车速度扰动退出，一旦摇杆给出非零指令或切回 `CHASSIS_FREE` 当拍无延迟切回 `DIRECT`。其他非 `STOP` 模式仍保留遥控失联（`remote_lost`）覆盖为 `HOLD` 的保护。
- 单轮力矩先受摩擦上限约束，再沿用电流/温度保护；四轮按照 `P(s)=k1·Στ²·s²+Σ(τ·ω)·s+k2·Σω²+P_no_load` 统一缩放，满足本周期功率预算。没有可行缩放解时提交零输出；已经超过预算的转速损耗本身不能靠电流指令消除。
- 退出驻车、进入 STOP、任一轮反馈失效或编码器单圈值非法、初始化或发送失败均使锁定目标失效并清 PID；重新进入时按当前有效反馈重新锁定，不追赶故障前旧位置。
- Remote_Task 在普通失联时只置 `remote_lost`、清遥控输入，不改 `actChassis`。Chassis_Task 在已有调度锁内同摇杆一起取失联快照，由控制层覆盖为 `CHASSIS_BEHAVIOR_HOLD`；功率策略仍取原拨杆模式，电流、温度及供电保护不变。收到有效帧清失联状态并恢复原模式行为；首帧前不置失联。`s2=2` 仍为原 `CHASSIS_STOP` 急停及锁存复位流程，优先于 HOLD，急停后失联不会重新使能。
- `HOLD` 是带电驻车，不是硬件禁用；静止且无位置误差时 PID 输出可以为零。轮胎打滑时锁轮不代表车身绝对位置不变，CAN 提交成功也不代表电机已经收到。初始位置增益、推车恢复、停车冲击、发热和断联保护均未上板验证。
- 现有电机解码依赖相邻反馈判断转子单圈回绕；缺帧造成的圈数歧义仍是原始位置来源限制。本次不改解码、CAN 字节序列、总线时序或恢复流程。

所有行为解算完成后统一对 `(target->vx, target->vy)` 做合速度限幅：模长超过 `CHASSIS_MAX_TRANSLATION_MPS`（5.0 m/s）时等比例缩放保持方向。

### 航向基准门控

编号 2～6 均依赖 `chassis_yaw`。在 `resolve_target` 中：

- 若 `!feedback->imu_valid`，或处于 `CHASSIS_AUTO` 且 `!feedback->heading_aligned`，强制降级为 `CHASSIS_BEHAVIOR_STOP`（零速度目标、清 PID 状态并提交零电流指令）；基准恢复后自动继续。
- `DIRECT`、`GIMBAL_FOLLOW` 和 `HOLD` 不依赖世界航向，不受该门控影响。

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
- 不限功率模式（`s2=1`：`CHASSIS_FREE_UNLIMITED`、`CHASSIS_FOLLOW_UNLIMITED`、`CHASSIS_SPIN_UNLIMITED`）下，无论裁判是否在线，发给电容的功率上限一律按 `CHASSIS_SUPPLY_POWER_LIMIT_W`（`480 W`）转发，保持 `enable_dcdc` 允许电容充电；
- 其余模式（功率控制与停止）：裁判在线时转发 `power_limit_w` 与 `buffer_energy_j`；裁判离线时上限按 `CHASSIS_POWER_OFFLINE_LIMIT_W`、缓冲能量按协议 60 J 的 50% 即 `CHASSIS_SUPERCAP_OFFLINE_BUFFER_J=30` 转发；裁判恢复后立即优先使用真实值；
- `enable_dcdc` 由 `feedback.supercap_allow`（电容在线且板端错误等级为 0）决定，不依赖裁判；功率 boost 另要求 `feedback.supercap_enabled`（板端反馈 AB 输出已开启）。

### 停机与复位（`reset_control`）

触发条件：
1. `mode == CHASSIS_STOP`，或解算后的行为为 `CHASSIS_BEHAVIOR_STOP`；
2. 任一轮电机反馈超时离线（四轮共同解算整车速度，单轮离线估计失效）；
3. `resolve_target` 产生非有限速度目标（NaN/Inf）；
4. `chassis_port_send()` 返回 `false`。

动作：复位 `vx/vy/wz/follow` 及 4 路 `wheel_pid`，清零卡死/冷却计数并使驻车目标失效，调用 `chassis_power_reset()`；STOP、离线或异常目标通过 `chassis_port_send(zero_output)` 提交四轮零指令，发送失败则返回任务重试，不代表零指令已经送达。保持 `spin_forward` 不变。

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

## 本次硬件、内存与并发核查（2026-12-12）

本次只增加 CPU 侧位置反馈、驻车状态和控制分支，不修改 `.ioc`、生成区、外设字节序列、DMA/NVIC 配置、任务栈或堆。下列地址来自最终 Debug ELF/map；编译和主机回归不能替代上板。

| 项 | 结论与依据 |
|---|---|
| 1 内存区域与实际位置 | `STM32F407xx_FLASH.ld` 仍定义主 SRAM 128 KiB、CCM 64 KiB、FLASH 1 MiB。`remote_lost` 位于 `0x200091d4`/1 B、`hold_position` 位于 `0x20009fe4`/16 B、`hold_active` 位于 `0x20009ff4`/1 B、反馈工作区位于 `0x20009ff8`/88 B、原始 `motor_state` 位于 `0x2000a0f8`/144 B，均为主 SRAM 静态对象。 |
| 2 DMA 可达与映射 | CAN1 由 CPU 读 FIFO/写邮箱，不使用 DMA；新增对象不交给 DMA。原 USART3 RX 仍为 DMA1 Stream1/Channel4、Byte、Circular，128 B 缓冲在 `0x200091d8`。未改变已有 DMA 映射；独立手册/勘误核验和实测未验证。 |
| 3 生命周期 | 锁定目标和反馈工作区为静态对象；驻车输出数组仅同步借给发送接口，`HAL_CAN_AddTxMessage` 在返回前复制到邮箱，不持有栈地址。失败使锁定目标失效，下一次完整有效反馈才重新捕获。 |
| 4 指针、初始化与类型 | 沿用内部有效 `command/feedback/output` 契约，无新异步指针或不安全强制转换。四个目标捕获完整后才置 `hold_active`；位置为 `int32_t`，直接读取既有累计编码器值；驻车前检查四轮单圈编码器有效性。主机 ASan/UBSan 未发现新增非法访问；实际硬件访问未验证。 |
| 5 数组、长度和整数范围 | 所有新增循环固定四轮，沿用轮数/ID 编译期检查；CAN 帧长度与协议检查不变。累计角度由 `int16_t r×8192+单圈角度` 生成，按方向归一化后的差值在 `int32_t` 内，再处理 `2^29` 回绕。正反回绕与方向反转回归通过；原始缺帧造成的圈数歧义未消除。 |
| 6 共享与同步 | CAN1 RX ISR 唯一写原始反馈；新增位置在原任务 BASEPRI 临界区内与轮速、在线状态一起读取。HOLD 目标/标志仅 Chassis 任务写读。`remote_lost` 为模块公开的单一失联状态，仅由 Remote_Task 写；Chassis_Task 在已有调度锁内与摇杆一起读取并装配本周期命令，读取期间不切换到写入任务，不与 ISR/DMA 共享。模式仍由 Remote 唯一写，Chassis 用短调度锁取一次模式；摇杆与模式仍非同一聚合发布边界，原有切换点一致性缺口未一并重构。 |
| 7 ISR API 与有界性 | 没有新增 ISR 运算或 API。CAN1 RX0 优先级 5，与 FreeRTOS 可调用中断上限一致；原 `osKernelGetTickCount` 和 ISR 临界区接口合法。位置/PID/功率运算在任务临界区外。单帧处理固定长度，但原 FIFO 清空循环与整体 ISR WCET/嵌套峰值未验证。 |
| 8 所有者、初始化与恢复 | Chassis 负责 CAN1、控制初始化/发送及失败重试，CAN1 ISR 负责反馈；Remote 负责 USART3 接收恢复、拨杆模式和失联状态，不写锁定位置；失联不再修改拨杆模式。CAN2/超电路径沿原 owner；不同时启用 MotorTest。 |
| 9 阻塞与调度 | 不新增任务、队列、互斥量、等待或忙等；保留 Chassis 2 ms `osDelayUntil`、发送/初始化失败 100 ms 重试及 Remote 10 ms 信号量等待。驻车计算固定四轮；实际 deadline、调度饥饿和抢占影响未验证。 |
| 10 栈、RAM 与堆 | 最终 RAM 57,232 B、FLASH 108,204 B、CCM 0 B。32 KiB `heap_4` 的 `ucHeap` 在 `0x20000e94`；无新增动态分配。目标 ARM `-Werror -fstack-usage`：update 208 B（改动前单函数 144 B）、Chassis 72 B、Remote 32 B、反馈 96 B、发送 64 B；不是完整调用链或栈水位。保留 Chassis 2048 B、Remote 512 B、MSP 8192 B，不缩栈；栈/堆运行期余量和 CPU 占用未验证。 |
| 11 MCU 与接线 | 工程配置 STM32F407IGH6/Cortex-M4，CAN1 PD0/PD1、1 Mbit/s，逻辑轮序 ID 2/3/4/1 沿当前配置；不引入其他系列 DMA/cache 假设。实物型号、转子反馈连续性、接线和方向未验证。 |
| 12 构建、静态与上板 | Debug 全量构建、五个相关源文件按目标 ARM 参数 `-Werror` 编译、差异格式检查通过；新增 HOLD/STOP 与遥控急停后失联回归通过，完整主机回归 10/11 通过。旧运动仿真仍失败：当前并行调参后 vx=4.8682 m/s，旧断言要求 1.9～2.3 m/s；保留原断言，不改本次以外参数。未上板，正常驻车、推车恢复、滑移、发热、断线/重连、实际零指令送达和实时性均未验证。 |

## 6. 参数配置与关联文档

- 整车机械、限幅、小陀螺与 PID 参数：`chassis_config.h`
- 电机轮序、方向与电流换算：`chassis_port_config.h`、`chassis_port.h`
- 功率模型、虚拟缓冲与超电策略：`chassis_power_config.h`、`chassis_power.h`、[supercap_power.md](../../../docs/chassis/supercap_power.md)
- 上位机 `0x1002` 控制帧协议：[UART_COMMUN_USAGE.md](../commun/UART_COMMUN_USAGE.md)、[COMMUN_PROTOCOL.md](../commun/COMMUN_PROTOCOL.md)
- 融合系统世界航向（`W` 系）方案：[imu_fusion_heading_plan.md](../../../docs/imu_fusion_heading_plan.md)；本地 IMU 方案：[local_imu_solution.md](../../../docs/local_imu_solution.md)

## 7. 上车前待确认与未接线项

1. **IMU yaw 方向**：俯视逆时针转动底盘时 `chassis_yaw` 必须增大，反向会导致世界系平移镜像及朝向环正反馈。
2. **IMU 有效性与超时**：`imu_valid` 无效时世界系行为（含遥控小陀螺）会降级为 `STOP`；目前 `imu_valid` 不含看门狗超时判断，若 `INS_Task` 卡死可能停留在旧航向。
3. **参数标定**：`CHASSIS_MASS_KG`、`CHASSIS_INERTIA_KGM2`、`CHASSIS_FRICTION_COEFFICIENT`、快速/变速小陀螺转速及功率模型系数均待实车标定。
4. **未接线项**：`gimbal_yaw_offset` 恒为 `0`；`LAUNCH_RAMP` 当前无模式选用，`GIMBAL_FOLLOW` 行为保留但原跟随档已改为变速小陀螺。
