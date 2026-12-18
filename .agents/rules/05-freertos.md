---
trigger: glob
globs: "user/task/**/*.c,user/task/**/*.h,Core/Src/freertos.c,Core/Inc/FreeRTOSConfig.h"
description: FreeRTOS and CMSIS-RTOS2 abstraction, task style, scheduling parameters, event waits, and 4 synchronization mechanisms.
---

# 05 · FreeRTOS / CMSIS-RTOS2 任务与并发同步规范

## 1. RTOS 抽象层边界

- **MUST**：任务创建、调度、延时、信号量与互斥量统一使用工程选定的 RTOS 抽象层（如 CMSIS-RTOS2：`cmsis_os2.h` 的 `osKernelGetTickCount`、`osDelayUntil`、`osSemaphoreAcquire/Release`、`osMutexAcquire/Release`、`osKernelLock/RestoreLock`）。
- **FORBIDDEN**：除下文第 4 节明确允许的底层任务/ISR 临界区特例外，在任务业务代码中直接调用原生 FreeRTOS API（`FreeRTOS.h`、`task.h`、`xTask*`、`vTask*`、`pdMS_TO_TICKS`）。
- **SHOULD**：不为“架构标准化”额外增加 Task、Queue、Mutex 或抽象层。按数据语义选择最简单且正确的原语：只要最新值用快照，必须保序用队列，单事件唤醒用信号量，多独立事件位合并才用 `osThreadFlags`/任务通知；`FORBIDDEN` 叠加多种机制“求安心”。

## 2. 等待、信号量与任务通知

- **SHOULD**：普通单事件唤醒、接收处理与超时检查优先使用已有阻塞等待接口（如 `osSemaphoreAcquire()`），无固定周期时 `FORBIDDEN` 用忙等轮询或额外 `osDelay()` 替代阻塞等待。
- **MUST**：使用 `osThreadFlags`/任务通知时，明确发送方、接收方与每位唯一含义，并处理清除方式、重复通知、丢通知和超时返回；ISR 只能调用允许的 ISR 版本。
- **MUST**：信号量与线程标志只负责事件同步，不承载帧内容、数据长度或缓冲区所有权；数据仍经快照、队列或 DMA 写位置交接。

## 3. 任务风格与创建调度参数

- **SHOULD（主流程直观）**：任务入口直接呈现五步主流程：1. 初始化模块状态 → 2. 启动外设/接收 → 3. 阻塞等待事件或固定周期处理 → 4. 执行超时与故障处置 → 5. 进入下一循环。驱动、协议解析与算法留在功能模块。
- **MUST（生成边界）**：线程及公共信号量/互斥量按工程配置流程创建（见 `08-code-generation.md`），不手写占位对象掩盖缺少生成配置的链接错误。
- **SHOULD（任务头注释）**：任务源文件开头用中文注明创建名称、入口函数、优先级、栈大小及单位、所需信号量名称/初值/最大值、生成句柄名与可选启用条件（涉及看门狗监控时同步注明心跳点与超时依据）。
- **MUST（参数归属）**：任务周期、启动等待与重试间隔放在任务文件而非硬件/算法配置头；控制器所需时钟与采样周期由任务传入，避免双份定义。
- **MUST**：任务间初始化依赖由真实就绪状态与安全默认输出保证，`FORBIDDEN` 依赖创建顺序或优先级碰巧成立。

## 4. 共享数据同步：四种机制的合理使用

同步范围 `MUST` 仅包围真实共享数据的交接、快照复制、队列索引更新或有界外设提交；`FORBIDDEN` 把整段拼帧、校验、发送或控制循环包进临界区，也 `FORBIDDEN` 叠加调度锁与全局关中断。以下任务侧机制均要求内核已启动，ISR 禁用调度锁与互斥量：

| 机制 | 适用范围 | 保护边界与限制 |
|---|---|---|
| `osMutex` | 多任务竞争共享资源（多写入者或无法压缩为极短复制的访问） | 可阻塞；ISR 禁用；不阻止 ISR/DMA 或未持锁者 |
| `osKernelLock` | 单核中仅任务参与的极短快照复制、读改写或索引切换 | 禁任务切换，中断仍运行；不保护任务-ISR 并发，不暂停 DMA |
| FreeRTOS 任务/ISR 临界区 | 任务与允许调用 RTOS API 的 ISR 共享极短状态 | 任务与 ISR 分别用对应接口；高于 `MAX_SYSCALL` 的 ISR 不受其屏蔽 |
| CMSIS-Core `PRIMASK` | 明确需屏蔽全部可屏蔽中断的极短底层操作 | 影响面最大，非默认方案；不暂停 NMI/HardFault/DMA |

### 使用细则
1. **互斥量 `osMutex`**：成功返回 `osOK` 后才进入临界操作；设超时须处理失败；保持一致多锁顺序，及时释放，防止优先级反转与死锁；不能替代异步发送缓冲所有权。
2. **调度锁 `osKernelLock`**：
   - 存在嵌套可能时使用保存/恢复模式，并先校验非负返回值（负值表示调用上下文非法，不得继续操作或传给恢复函数）；若目标 CMSIS 封装的 `osKernelRestoreLock(1)` 会重复挂起调度器，则仅在 `previous_lock == 0` 时恢复：
     ```c
     const int32_t previous_lock = osKernelLock();
     if (previous_lock >= 0)
     {
         /* 极短任务间快照复制或状态更新（严禁阻塞/延时/调触发调度接口）。 */
         if (previous_lock == 0)
         {
             (void)osKernelRestoreLock(previous_lock);
         }
     }
     ```
   - 仅当明确保证入口未锁调度且无嵌套时，方可使用成对 `osKernelLock()` / `osKernelUnlock()`。
3. **FreeRTOS 临界区特例**：
   - 任务侧成对同层使用 `portENTER_CRITICAL()` / `portEXIT_CRITICAL()`（或 `taskENTER_CRITICAL()`），ISR 侧使用保存/恢复掩码的 `taskENTER_CRITICAL_FROM_ISR()` / `taskEXIT_CRITICAL_FROM_ISR(saved_mask)`，严禁混用。
   - 临界区内严禁延时、等待、取互斥量、等传输完成或跑 CRC/复杂算法；对优先级数值小于 `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` 的紧急中断须另行核对并发保护。
4. **`PRIMASK`**：必须保存原值 `uint32_t primask = __get_PRIMASK(); __disable_irq(); ... __set_PRIMASK(primask);`，`FORBIDDEN` 用无条件 `__enable_irq()` 恢复；严禁等待依赖中断完成的事件。
5. **断点调试提醒**：硬件断点暂停时 DMA 仍可能继续运行且 tick 停止，关键通信/超时/恢复逻辑必须以全速上板结果为准（E4）。
