
## 4. USART1 协议详解（上位机 ↔ 底盘，460800 bps 8N1）

USART1 仅使用真实来源：底盘状态取自有效且新鲜的 IMU 与云台反馈，裁判转发取自 `judge_data`。模拟来源与测试切换已移除；收发沿用本节协议、正式调度、CRC16、DMA 所有权及 TX/RX 独立错误恢复。

### 4.1 统一帧封装（所有双向帧共用，紧凑无对齐填充）

所有 USART1 帧（控制、哨兵、雷达、底盘状态、16 项裁判转发）统一使用同一紧凑封包，**没有任何结构体填充字节或多余保留位**；所有多字节量为**小端**，浮点为 IEEE-754 32 位，帧尾为 **CRC16**（多项式 0x1021 的反射实现，初值 `0xFFFF`，无结果异或，低字节在前），覆盖 SOF 到载荷末的全部字节：

```text
Offset  Size   Field
  0       1    SOF            固定 0x5A
  1       1    payload_length 载荷字节数 N（不含帧头 4 B、timestamp 4 B、CRC16 2 B）
  2..3    2    cmd_id         uint16_t LE，命令标识
  4..7    4    timestamp      uint32_t LE，时间戳（ms）
  8..8+N-1 N   payload        紧凑小端载荷，无任何 padding
  8+N     2    crc16          uint16_t LE，覆盖偏移 0 到 7+N 的全部字节
整帧长度 = 10 + N 字节
```

### 4.2 `cmd_id = 0x1002` 上位机控制帧（上位机 → 底盘，`N = 23`，整帧 **33 B**，50～100 Hz）
- **职责边界**：同时承载全自动底盘控制命令与云台上位机动作指令；采用单槽最新值覆盖（无队列）。
- **门控与超时**：仅在遥控器切至 `CHASSIS_AUTO`（`s2=3, s1=2`）时由底盘采用；`Chassis_Task` 验证 `vx/vy/wz` 均有限后才刷新 `WATCH_NAV`（200 ms）。`gimbal_tar_angle` 与 `gimbal_pat_angle` 有限时同步更新 `0x313` 发送源。
- **导航世界系速度**：`vx/vy` 为导航世界系（互补滤波 W 系 `ψ_WB`），`Chassis_Task` 按 `chassis_spin` 选择 `TRANSLATE`（0）或 `SPIN_FAST`（1），未完成 W 系对齐前底盘门控为 `STOP`；`chassis_spin=1` 时 `wz` 不采用，自转速度由底盘按 `CHASSIS_SPIN_FAST_RATIO` 配置产生。
- **载荷布局**（帧头固定 `5A 17 02 10`，紧凑无填充）：

| 偏移 | 类型 | 字段 | 校验/约束 |
|---|---|---|---|
| `0..3` | `uint8[4]` | `header` | `0x5A, 23, 0x02, 0x10` |
| `4..7` | `uint32_t` | `timestamp` | 上位机时间戳 |
| `8..11` | `float` | `vx` | 导航世界系 x 速度（m/s，向前为正），须有限 |
| `12..15` | `float` | `vy` | 导航世界系 y 速度（m/s，向左为正），须有限 |
| `16..19` | `float` | `wz` | 底盘自转角速度（rad/s，逆时针为正），须有限；`chassis_spin=1` 时不采用 |
| `20` | `uint8_t` | `chassis_spin` | 允许 `0/1`：`0` 按 `wz` 走导航世界系直控（`TRANSLATE`），`1` 走导航世界系快速小陀螺（`SPIN_FAST`） |
| `21` | `uint8_t` | `pitch_cmd` | 允许 `0..3`（`0` 升起、`1` 保持高位、`2` 降低、`3` 保持低位）；原值转发到 `0x313` byte0 |
| `22` | `uint8_t` | `gimbal_model` | 允许 `0/1/2` |
| `23..26` | `float` | `gimbal_tar_angle` | 云台目标角（rad，云台坐标系），须有限 |
| `27..30` | `float` | `gimbal_pat_angle` | 云台巡逻范围（rad），须有限 |
| `31..32` | `uint16_t` | crc16 | CRC16 LE，覆盖偏移 `0..30` 的全部字节 |

### 4.3 `cmd_id = 0x1003` 哨兵自主决策帧（上位机 → 底盘，`N = 4`，整帧 **14 B**，低频事件）
- **职责边界**：转发 4 B `sentry_cmd_t` 给 `judge_send_sentry()`（经 USART6 裁判 `0x0301` 子 ID `0x0120`）。若云台 0x320 有效且 `energy_mechanis_done` 为 1（链路 20 ms 内），转发前强制将 bit24（开符确认）置 1；云台离线或超时则保持上位机原值。刷新 `WATCH_HOST`，**不刷新** `WATCH_NAV`。
- **字节布局**：`[0..3]` `0x5A, 4, 0x03, 0x10` | `[4..7]` `timestamp` | `[8..11]` `sentry_cmd_t`（4 B） | `[12..13]` `crc16`（LE）。

### 4.4 `cmd_id = 0x1004` 导航雷达航向观测帧（上位机 → 底盘，`N = 7`，整帧 **17 B**，100 Hz / 10 ms）
- **职责边界**：提供雷达相对上电零参考航向 `r` 与上位机本地测得的观测年龄 `age_ms`；延迟判断全部基于各自本地时钟，不比较跨系统历元。底盘在 `UartCom_Task` 接收入口按 `sample_tick = now_tick - age_ms - UART_RADAR_RX_DELAY_MS` 折算本地采样时刻并写入单槽快照 `received_radar`（单调非零写序号 `seq`），由 `INS_Task`（仅自动导航在线时融合）与 `CanCom_Task`（转发 `0x314`）各自按 `seq` 去重消费。刷新 `WATCH_HOST`，**不刷新** `WATCH_NAV`。
- **字节布局**（帧头固定 `5A 07 04 10`）：

| 偏移 | 类型 | 字段 | 校验/约束 |
|---|---|---|---|
| `0..3` | `uint8[4]` | `header` | `0x5A, 7, 0x04, 0x10` |
| `4..7` | `uint32_t` | `timestamp` | 上位机本地时间戳（ms），底盘不用于跨系统历元比较 |
| `8..11` | `float` | `yaw_rad` | 雷达航向 `r`（rad）；`valid=1` 时须 `isfinite()` |
| `12..13` | `uint16_t` | `age_ms` | 上位机发送前测得的观测年龄 `t_host_send - t_lidar_sample`（ms，同机时钟相减）；`0xFFFF` 表示无效（底盘按 `valid=0` 处置） |
| `14` | `uint8_t` | `valid` | 允许 `0/1` |
| `15..16` | `uint16_t` | crc16 | CRC16 LE，覆盖偏移 `0..14` 的全部字节 |

### 4.5 `cmd_id = 0x1001` 底盘状态反馈帧（底盘 → 上位机，`N = 9`，整帧 **19 B**，周期 10 ms / 100 Hz）
- **职责边界**：有效且新鲜的 IMU 样本每 10 ms 优先发送，无填充、无保留位。样本异常或年龄达到 100 ms 时停发整条状态帧，裁判转发仍继续；协议无姿态有效位，上位机须自行按接收超时判断失效。
- **字节布局**（帧头固定 `5A 09 01 10`）：

| 偏移 | 类型 | 字段 | 语义与单位 |
|---|---|---|---|
| `0..3` | `uint8[4]` | `header` | `0x5A, 9, 0x01, 0x10` |
| `4..7` | `uint32_t` | `timestamp` | 底盘发送时刻 `osKernelGetTickCount()`（ms） |
| `8..11` | `float` | `chassis_yaw` | 当前有效航向（rad，`[-π, π)`）：自动导航已对齐时为 W 系 `ψ_WB`，其余模式为本地 IMU 系 `ψ_IB`；IMU 无效或过期时不发送该帧 |
| `12..15` | `float` | `chassis_wz` | 底盘偏航角速度（rad/s） |
| `16` | `uint8_t` | `pitch_status` | 小云台状态（0/1），云台离线时置 0 |
| `17..18` | `uint16_t` | crc16 | CRC16 LE，覆盖偏移 `0..16` 的全部字节 |

### 4.6 `cmd_id = 0x0001..0x020D` 裁判状态转发帧（底盘 → 上位机，`N = 1..40`，整帧 **11～50 B**，按变更轮询发送）

裁判状态转发把 USART6 裁判链路已解析的 16 项状态类命令原样送给上位机，**不做字段重编码、不量化、不打包**：UART 载荷就是 `judge_data` 中该命令对应 `__attribute__((packed))` 结构体的字节序列。此前文档中的“`0x5A` 转发帧”指的就是这一组帧，`0x5A` 是 SOF，不是命令 ID。

#### 4.6.1 数据来源与生命周期

- `Judge_Task` 从 USART6 接收并解析裁判帧，按命令 ID 写入 `judge_data` 对应成员，置位 `valid_mask`，并把该命令的 `update_tick` 记录为**本地接收时刻** `osKernelGetTickCount()`。
- 裁判链路连续 `JUDGE_LINK_TIMEOUT_MS = 500 ms` 无有效帧时，`judge_clear()` 清零整包 `judge_data`（含 `valid_mask`、`update_tick`），UART 侧随后不再转发任何裁判数据；协议**没有专门的裁判失效通知帧**。
- 单项 `JUDGE_DATA_FRESH_TIMEOUT_MS = 300 ms` 是底盘控制层（`judge_is_fresh()`）的使用判据，**不参与 UART 转发判据**；转发只检查 `valid_mask` 和 `update_tick` 是否变化。
- 上电或 `judge_clear()` 后 `valid_mask = 0`，在收到对应裁判命令前不会发送该项。上位机不得假设 16 项都会出现，也不应把未出现的项当作“值为 0”。

#### 4.6.2 帧封装

与 4.1 完全一致：

```text
0x5A | payload_length(N) | cmd_id(2, LE) | timestamp(4, LE) | payload(N) | crc16(2, LE)
```

- `cmd_id` 直接使用裁判命令 ID（`0x0001`…`0x020D`），不做重映射。
- `timestamp` 是**底盘发送时刻**的 `osKernelGetTickCount()`，不是裁判命令的接收时刻；裁判接收时刻只保存在底盘内部 `judge_data.update_tick`，不随帧传输。
- `payload` 为对应命令的紧凑结构体字节，长度 `N` 见 4.6.4；整帧长度 `10 + N`，CRC16 覆盖偏移 `0..8+N-1`。

#### 4.6.3 调度、去重与重试

- `UartCom_Task` 每 2 ms 调用一次 `uart_send_update()`，每次调用**至多起发一帧**。
- 最小起发间隔 `UART_SEND_MIN_INTERVAL_MS = 2 ms`，从上次成功启动 DMA 的时刻计算。
- `0x1001` 有效状态帧每 `10 ms` 优先发送；未到周期或 IMU 样本无效/过期时，本次调用可发送一项裁判转发帧。
- 裁判项按 `judge_packets[]` 顺序从 `next_judge_packet` 开始轮询，选中第一个同时满足以下条件的项：
  1. `valid_mask` 对应位为 1；
  2. 该项从未成功发送过，或 `update_tick` 与上次成功发送时记录的值不同。
- 发送成功后记录 `judge_sent_mask` 与 `judge_sent_ticks[index]`，并把 `next_judge_packet` 前移；发送失败（`gState` 忙、HAL 启动失败）**不更新去重状态**，后续调用重试。
- 同一项只在裁判命令更新后重发，**没有周期性重复发送，也没有应用层 ACK/重传**；单帧在线路上丢失后，要等该项下一次更新才会再次出现。
- 组帧前同时检查 `gState`、TX DMA Stream `EN` 和 `DMAT`；超过既有 50 ms 窗口时尝试中止，中止失败或 `EN` 仍启用时不复用缓冲。当前 HAL 原始 `UART_DMAError` 可能同时结束两方向，`uart_rx_start`/`uart_tx_start` 每次启动后安装按 Stream 隔离的错误回调，恢复只由对应 owner 任务执行。RX 瞬态重启仅清残帧，不清已校验待消费命令。
- 理论发送上限受 2 ms 节流限制约 500 帧/s；`0x1001` 每 10 ms 占用 1 个时隙后，裁判转发可用约 400 帧/s。实际裁判状态项通常 10～30 Hz，远低于上限。

#### 4.6.4 命令与载荷总表

| `cmd_id` | 载荷 `N` | 整帧 | 内容 | 源结构体（`judge.h`） |
|---|---:|---:|---|---|
| `0x0001` | 11 | 21 | 比赛状态 | `game_status_t` |
| `0x0002` | 1 | 11 | 比赛结果 | `game_result_t` |
| `0x0003` | 24 | 34 | 机器人血量 | `game_robot_hp_t` |
| `0x0101` | 8 | 18 | 场地事件 | `event_data_t` |
| `0x0104` | 3 | 13 | 裁判警告 | `referee_warning_t` |
| `0x0105` | 3 | 13 | 飞镖发射信息 | `dart_info_t` |
| `0x0201` | 17 | 27 | 机器人性能体系 | `robot_status_t` |
| `0x0202` | 14 | 24 | 缓冲能量与射击热量 | `power_heat_data_t` |
| `0x0203` | 12 | 22 | 机器人位置 | `robot_pos_t` |
| `0x0204` | 7 | 17 | 机器人增益 | `buff_t` |
| `0x0206` | 7 | 17 | 伤害状态 | `hurt_data_t` |
| `0x0207` | 7 | 17 | 实时射击 | `shoot_data_t` |
| `0x0208` | 8 | 18 | 允许发弹量 | `projectile_allowance_t` |
| `0x0209` | 6 | 16 | RFID 模块状态 | `rfid_status_t` |
| `0x020B` | 40 | 50 | 地面机器人位置（最长帧） | `ground_robot_position_t` |
| `0x020D` | 14 | 24 | 哨兵自主决策信息同步 | `sentry_info_t` |

不转发 `0x0301`（交互数据）和 `0x0303`（小地图命令）：前者载荷长度可变、属于请求/响应交互，后者不属于 16 项状态转发表。

#### 4.6.5 逐项载荷字节布局

> 偏移均相对**载荷起点**；整帧偏移 = 载荷偏移 + 8。多字节为小端，浮点为 IEEE-754 binary32。载荷由 packed 结构体原样复制，存在非对齐字段（`uint64` 位于偏移 3/6，`float` 位于偏移 3），上位机必须按字节解析，不能直接把载荷映射成对齐结构体。位域按小端序低比特在前。

##### `0x0001` 比赛状态（11 B）

| 载荷偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0 | `uint8` bit0..3 | `game_type` | 比赛类型 |
| 0 | `uint8` bit4..7 | `game_progress` | 当前比赛阶段 |
| 1..2 | `uint16` | `stage_remain_time` | 当前阶段剩余时间，s |
| 3..10 | `uint64` | `sync_timestamp` | UNIX 时间，仅在正确连接裁判 NTP 后有效；未连接时按原值转发 |

##### `0x0002` 比赛结果（1 B）

| 载荷偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0 | `uint8` | `winner` | 获胜方 |

##### `0x0003` 机器人血量（24 B）

| 载荷偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0..1 | `uint16` | `ally_1_robot_hp` | 己方 1 号重装机器人血量 |
| 2..3 | `uint16` | `reserved` | 保留，原样转发 |
| 4..5 | `uint16` | `ally_3_robot_hp` | 己方 3 号步兵血量 |
| 6..7 | `uint16` | `ally_4_robot_hp` | 己方 4 号步兵血量 |
| 8..9 | `int16` | `damage_difference` | 己方总伤害减对方总伤害 |
| 10..11 | `uint16` | `ally_7_robot_hp` | 己方 7 号哨兵血量 |
| 12..13 | `uint16` | `outpost_r_hp` | R 前哨血量 |
| 14..15 | `uint16` | `ally_base_hp` | 己方基地血量 |
| 16..17 | `uint16` | `outpost_b_hp` | B 前哨血量 |
| 18..19 | `uint16` | `enemy_base_hp` | 对方基地血量 |
| 20..21 | `uint16` | `ally_control_degree` | 己方累计控制度 |
| 22..23 | `uint16` | `enemy_control_degree` | 对方累计控制度 |

##### `0x0101` 场地事件（8 B）

| 载荷偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0..3 | `uint32` | `event_data` | 场地事件位图 |
| 4..7 | `uint32` | `event_data_2` | 扩展场地事件位图 |

##### `0x0104` 裁判警告（3 B）

| 载荷偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0 | `uint8` | `level` | 警告等级 |
| 1 | `uint8` | `offending_robot_id` | 违规机器人 ID |
| 2 | `uint8` | `count` | 累计次数 |

##### `0x0105` 飞镖发射信息（3 B）

| 载荷偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0 | `uint8` | `dart_remaining_time` | 飞镖剩余时间 |
| 1..2 | `uint16` | `dart_info` | 飞镖状态位 |

##### `0x0201` 机器人性能体系（17 B）

| 载荷偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0 | `uint8` | `robot_id` | 本机器人 ID |
| 1 | `uint8` | `robot_level` | 机器人等级 |
| 2..3 | `uint16` | `current_hp` | 当前血量 |
| 4..5 | `uint16` | `maximum_hp` | 血量上限 |
| 6..7 | `uint16` | `shooter_barrel_cooling_value` | 枪口每秒冷却值 |
| 8..9 | `uint16` | `shooter_barrel_heat_limit` | 枪口热量上限 |
| 10..11 | `uint16` | `chassis_power_limit` | 底盘功率上限，W |
| 12..15 | `float` | `bullet_speed_limit` | 射击初速度上限，m/s |
| 16 | `uint8` bit0 | `power_management_gimbal_output` | 云台口输出 |
| 16 | `uint8` bit1 | `power_management_chassis_output` | 底盘口输出 |
| 16 | `uint8` bit2 | `power_management_shooter_output` | 发射口输出；其余位保留 |

##### `0x0202` 缓冲能量与射击热量（14 B）

| 载荷偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0..1 | `uint16` | `reserved_1` | 保留，原样转发 |
| 2..3 | `uint16` | `reserved_2` | 保留，原样转发 |
| 4..7 | `float` | `reserved_3` | 保留，原样转发 |
| 8..9 | `uint16` | `buffer_energy` | 底盘缓冲能量，J |
| 10..11 | `uint16` | `shooter_17mm_barrel_heat` | 17mm 发射机构热量 |
| 12..13 | `uint16` | `shooter_42mm_barrel_heat` | 42mm 发射机构热量 |

##### `0x0203` 机器人位置（12 B）

| 载荷偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0..3 | `float` | `x` | 位置 x，m |
| 4..7 | `float` | `y` | 位置 y，m |
| 8..11 | `float` | `angle` | 测速模块朝向，度，正北为 0 |

##### `0x0204` 机器人增益（7 B）

| 载荷偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0 | `uint8` | `recovery_buff` | 回血增益 |
| 1..2 | `uint16` | `cooling_buff` | 冷却增益具体值 |
| 3 | `uint8` | `defence_buff` | 防御增益 |
| 4 | `uint8` | `vulnerability_buff` | 负防御增益 |
| 5..6 | `uint16` | `attack_buff` | 攻击增益 |

##### `0x0206` 伤害状态（7 B）

| 载荷偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0 | `uint8` bit0..3 | `armor_id` | 装甲/测速模块 ID；其他扣血原因为 0 |
| 0 | `uint8` bit4..7 | `hp_deduction_reason` | 血量变化类型 |
| 1..2 | `uint16` | `hit_sequence` | 命中事件序号 |
| 3..4 | `int16` | `hit_position_x` | 命中位置 x，mm |
| 5..6 | `int16` | `hit_position_y` | 命中位置 y，mm |

##### `0x0207` 实时射击（7 B）

| 载荷偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0 | `uint8` | `bullet_type` | 1：17mm；2：42mm |
| 1 | `uint8` | `shooter_number` | 1：17mm 发射机构；3：42mm 发射机构 |
| 2 | `uint8` | `launching_frequency` | 射速，Hz |
| 3..6 | `float` | `initial_speed` | 弹丸初速度，m/s；非对齐字段 |

##### `0x0208` 允许发弹量（8 B）

| 载荷偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0..1 | `uint16` | `projectile_allowance_17mm` | 17mm 允许发弹量 |
| 2..3 | `uint16` | `projectile_allowance_42mm` | 42mm 允许发弹量 |
| 4..5 | `uint16` | `remaining_gold_coin` | 剩余金币 |
| 6..7 | `uint16` | `projectile_allowance_fortress` | 堡垒储备允许发弹量 |

##### `0x0209` RFID 模块状态（6 B）

| 载荷偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0..3 | `uint32` | `rfid_status` | RFID 状态位图 |
| 4..5 | `uint16` | `rfid_status_2` | 扩展状态位图 |

##### `0x020B` 地面机器人位置（40 B，最长载荷）

| 载荷偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0..3 | `float` | `heavyengineer_x` | 己方重装机器人 x，m |
| 4..7 | `float` | `heavyengineer_y` | 己方重装机器人 y，m |
| 8..11 | `float` | `reserved1` | 保留，原样转发 |
| 12..15 | `float` | `reserved2` | 保留，原样转发 |
| 16..19 | `float` | `standard_3_x` | 己方 3 号步兵 x，m |
| 20..23 | `float` | `standard_3_y` | 己方 3 号步兵 y，m |
| 24..27 | `float` | `standard_4_x` | 己方 4 号步兵 x，m |
| 28..31 | `float` | `standard_4_y` | 己方 4 号步兵 y，m |
| 32..35 | `float` | `reserved3` | 保留，原样转发 |
| 36..39 | `float` | `reserved4` | 保留，原样转发 |

##### `0x020D` 哨兵自主决策信息同步（14 B）

| 载荷偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0..3 | `uint32` | `sentry_info` | 哨兵决策状态位图 |
| 4..5 | `uint16` | `sentry_info_2` | 扩展状态位图 |
| 6..13 | `uint64` | `sentry_info_3` | 扩展状态；非对齐字段 |

#### 4.6.6 失效与边界

- **裁判链路丢失**：`judge_clear()` 清空 `valid_mask` 后 UART 停止转发；因为没有周期性重发，上位机**无法仅凭“某项多久没收到”判断裁判链路是否丢失**（未变化的项本来就不会重发）。当前协议没有裁判链路状态位；`0x1001` 只能证明底盘 ↔ 上位机链路存活，不能证明 USART6 裁判链路正常。
- **发送失败**：USART1 TX 启动失败或 `gState` 忙时不更新去重状态，后续 2 ms 调用重试；单帧在线上丢失没有应用层重传。
- **数据新鲜度**：转发不附加新鲜度或有效位；上位机对安全相关项（如 `0x0201`/`0x0202`）应按自身策略限定使用窗口，或等待后续协议增加状态项。
- **未转发命令**：`0x0301`/`0x0303` 不进入本表；若上位机需要交互或小地图指令，需要另行扩展 `judge_packets[]`、发送缓冲和协议文档。

