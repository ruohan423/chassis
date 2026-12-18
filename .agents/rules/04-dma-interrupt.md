---
trigger: model_decision
description: Apply when designing, modifying, or reviewing DMA transfers, UART/SPI/CAN ISRs, HAL callbacks, circular buffers, TX/RX error handling, or task-ISR shared state.
---

# 04 · DMA、中断、串口收发与 12 项强制审查规范

## 1. 模块职责、执行上下文与资源所有权

1. **MUST（有界 ISR）**：ISR 只执行有界、短小、确定性的硬件取数、状态发布和必要唤醒；`FORBIDDEN` 在 ISR 中阻塞、执行复杂解析/CRC/控制算法、等待传输完成或长时间复制。
2. **MUST（合法 ISR API）**：ISR 只能调用当前中断优先级与 RTOS 端口明确允许的 ISR 版本 API；`FORBIDDEN` 在 ISR 中调用任务侧等待、互斥量或调度锁。
3. **MUST（唯一所有者）**：每个外设与 DMA Stream 必须有唯一明确所有者；无关任务 `FORBIDDEN` 分别初始化、启动、停止或重配同一 DMA/外设。
4. **SHOULD（按复杂度分层）**：ISR 获取数据并发布最小状态，任务或模块接口完成协议解析与业务更新；不为形式统一额外增设任务或队列。
5. **MUST（显式就绪状态）**：初始化依赖通过真实就绪标志与失败恢复保证，`FORBIDDEN` 依赖任务创建顺序、优先级或启动时序碰巧成立。
6. **MUST（最小同步范围）**：共享数据明确写入者、读取者、快照边界与同步机制；同步仅包围真实共享交接，不包围完整协议解析或控制流程。
7. **MUST（阻塞有界）**：任务中的阻塞须有明确等待对象与退出条件；审查锁顺序、超时、优先级反转、死锁、饥饿与高优先级忙等风险。

## 2. DMA 与异步缓冲区安全

- **MUST**：DMA 源/目的缓冲区及描述符依赖数据必须位于 DMA 可访问的主 SRAM（如 STM32F407 `FORBIDDEN` 放入 CCM RAM），并通过 `.map` 或符号地址核实。
- **MUST**：DMA 异步传输期间缓冲区必须保持有效且内容稳定；完成、错误或成功中止前 `FORBIDDEN` 复用发送缓冲区，也 `FORBIDDEN` CPU 与 DMA 无保护并发写入同一区域。
- **MUST**：无 D-Cache 的芯片（如 Cortex-M4 STM32F407）不照搬 M7 的 cache clean/invalidate，但仍 `MUST` 完整执行内存可达性、生命周期、对齐与所有权检查。
- **MUST**：任何 CPU 临界区、调度锁或关中断都不会暂停 DMA，发送缓冲所有权必须由状态机/回调严格管理。

## 3. 串口接收结构选型与循环 DMA 实现

先回答三个问题再选结构：到达速率与处理能力关系、是否每帧必保序还是只要最新值、帧格式（同步字/长度/校验、定长/不定长）。`FORBIDDEN` 把某一种结构当成所有串口的默认模板：

- **周期性状态流（只要最新值、速率远低于处理能力）**：循环 DMA + `IDLE` 中断，按 DMA 写位置读走所有新增字节；允许旧值覆盖，无需队列。
- **命令流（每帧不丢、保序或需应答）**：帧队列或消息缓冲，并显式定义队列满时丢新还是丢旧。
- **低速请求应答 / 一次性短读**：带超时的阻塞接收或中断接到单帧缓冲，不建常驻大缓冲。
- **高速连续原始流**：双缓冲 DMA，半满/全满交替处理。

### 循环 DMA + IDLE 实现要点
- **MUST**：RX DMA 使用 `DMA_CIRCULAR` 配合 `IDLE` 中断；缓冲区留足余量，不得仅按单帧长度分配。
- **MUST**：HAL 回调只记录必要 DMA 环绕状态并释放信号量；信号量仅表示“有新数据”，`FORBIDDEN` 将信号量或回调 `Size` 作为唯一数据边界/长度来源。
- **MUST**：任务唤醒后根据 DMA 当前写位置读取全部新增字节，支持单次处理半帧与多帧。
- **MUST**：信号量等待时间与链路超时时间分开定义（前者决定超时检查粒度，后者表示最后一帧距今时间），禁止混用；无固定周期时阻塞等待信号量，不忙等也不人为加固定 `osDelay()`。

```c
for (;;)
{
    if (osSemaphoreAcquire(rx_semaphore, RX_SEMAPHORE_WAIT_MS) == osOK)
    {
        uart_receive_process();
    }
    if (uart_receive_is_timeout(RX_LINK_TIMEOUT_MS))
    {
        control_input_clear();
        uart_receive_clear_state();
    }
}
```

## 4. 串口发送与接收错误分离（MUST）

UART TX 和 RX 是两条独立链路，HAL `HAL_UART_ErrorCallback()` 同时服务双向，`FORBIDDEN` 见错误回调就一律重启接收：

- **MUST**：先依据目标 HAL 实际行为判定错误方向再处置。例如 STM32F4 HAL 的 `UART_DMAError()` 在 TX DMA 错误时只结束 TX（`RxState` 仍为 `HAL_UART_STATE_BUSY_RX`），RX DMA 错误才会结束 RX；线路错误（`PE/NE/FE/ORE`）在 `ErrorCode` 中体现。应在注释中写明方向判定依据。
- **MUST**：仅当 RX 线路错误、RX DMA 错误或 RX 已停止时，才允许复位 RX 解析器、清空拼帧并重启接收。
- **MUST**：TX 与 RX 的缓冲区、状态、错误标志和恢复流程各自独立；同一回调服务多路 UART 时按当前 `huart` 实例隔离，`FORBIDDEN` 用单个 `error_pending` 混表双向错误。
- **FORBIDDEN**：仅 TX DMA 错误/发送卡死时置 RX 错误标志、清拼帧、重启 RX 或误触发接收链路超时；反之 RX 错误也不得中止无关 TX 或清空待发请求。
- **MUST（验证要求）**：上板验收须分别注入 RX 线路/溢出错误与 TX DMA 错误确认互不连带；未上板时标注“未验证（最高 E2/E3）”。

## 5. 完成前 12 项强制审查清单（MUST）

凡涉及硬件、内存、DMA、中断、RTOS 或共享数据的修改，在报告完成前 `MUST` 逐项回答以下 12 项，已验证项附依据与证据等级（E1–E4），无法确认项必须明写“未验证”：

1. 使用了哪些内存区域，相关对象实际位于何处？
2. DMA 能否访问所选缓冲区，DMA 映射是否与目标 MCU 和当前外设实例一致？
3. 所有同步及异步缓冲区的生命周期是否覆盖完整使用期？
4. 是否存在可能失效、为空、未初始化、越界、未对齐或类型不正确的指针？
5. 数组、复制、索引和长度计算是否可能越界或整数溢出？
6. 哪些任务、ISR、DMA 或回调访问共享数据，采用什么同步与所有权模型？
7. ISR 中调用的每个 API 是否在当前中断优先级和 RTOS 端口下合法？ISR 执行时间是否有界？
8. 每个相关外设、DMA Stream 和异步缓冲区由谁拥有，初始化和恢复由谁负责？
9. 任务是否可能死锁、长期阻塞、忙等、优先级反转或使其他任务饥饿？
10. 任务栈、异常栈、静态 RAM 和堆需求是否合理，依据是什么？
11. 实现是否匹配实际目标 MCU、链接脚本、`.ioc` 和板级接线，而不是其他 MCU 假设？
12. 是否已完成编译、静态检查和上板测试？未上板时硬件行为是否已明确标为未验证？
