---
trigger: glob
globs: "Core/**/*,*.ioc,cmake/stm32cubemx/**/*"
description: STM32CubeMX and code-generator boundaries, protected USER CODE zones, and mandatory change reporting.
---

# 08 · 代码生成工具产物与 CubeMX 边界规范

## 1. 禁止直接修改的范围（FORBIDDEN）

工程使用 STM32CubeMX（或同类代码生成工具）维护时，未经用户明确授权并接受重生成覆盖风险，`FORBIDDEN` 直接修改以下内容：

- 生成工具维护的配置文件（如 `*.ioc`）。
- 生成工具维护的外设初始化代码（UART/SPI/CAN/TIM/DMA/GPIO/RCC/NVIC）。
- 生成的 RTOS 线程、信号量、互斥量创建代码与句柄声明（如 `Core/Src/freertos.c` 非用户区）。
- 任何 `USER CODE BEGIN ...` / `USER CODE END ...` 保留区之外的生成代码。
- CMake/工程文件中由生成工具自动维护的段落（如 `cmake/stm32cubemx/`）。

## 2. 允许直接修改的条件（MAY）

仅以下情况可直接修改生成目录中的文件：
1. 修改严格位于明确的 `USER CODE BEGIN ...` / `USER CODE END ...` 保留区内。
2. 用户明确指示直接修改生成文件，并确认接受下次重生成覆盖的风险。
3. 文件不属于生成工具的职责范围（如 `user/` 下的独立用户模块）。

无法确认某文件是否会被生成工具覆盖时，`MUST` 先检查 `.ioc`、文件头注释与 `CMakeLists.txt` 确认，不得猜测直接改写。

## 3. 生成配置变更强制报告（MUST）

当需求必须修改 CubeMX 维护的硬件或 RTOS 配置时，`FORBIDDEN` 静默改动生成代码，应在回复中明确列出：

1. **不能安全直接修改的原因**（涉及哪些生成文件与覆盖风险）。
2. **需用户在图形界面（CubeMX）修改的具体配置**：
   - 启用/修改哪个外设实例（UART/SPI/CAN/TIM/IWDG 等）、分频/波特率或引脚；
   - DMA Stream/Channel 及 `Circular` / `Normal` 模式；
   - 是否启用 UART `IDLE` 中断及 NVIC 抢占优先级；
   - 需创建的 RTOS 线程/信号量/互斥量的名称、入口、优先级、栈大小（标明字节或 32 位字）及初值/最大值。
3. **重生成范围**：修改后需要重新生成哪些文件。
4. **后续用户代码落点**：重生成完成后，业务逻辑应写入哪些 `USER CODE` 保留区或 `user/` 独立模块。
