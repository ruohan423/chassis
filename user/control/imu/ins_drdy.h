#ifndef INS_DRDY_H
#define INS_DRDY_H

#include <stdbool.h>
#include <stdint.h>

/* BMI088 DRDY 硬件中断同步桥（控制层外设适配）：ISR 只锁存时间戳/置位标志，任务侧阻塞等待并取走样本。 */

/* 绑定当前线程为 BMI088 DRDY 中断（PC5 陀螺 / PC4 加计）的唯一消费者。
 * 仅在任务上下文进入采样循环前调用；调度器启动前或未绑定时 ISR 直接返回。 */
void ins_drdy_bind_current_task(void);

/* 在临界区内解除当前线程的 DRDY 绑定；任务退出或交接传感器所有权前必须调用。 */
void ins_drdy_unbind_current_task(void);

/* 阻塞等待一次硬件陀螺仪 DRDY（最长 timeout_ms 毫秒，禁止传入 osWaitForever）。
 * 收到时返回 true，并将 ISR 入口锁存的 DWT 周期戳写入 gyro_cycles_out（可为 NULL）；
 * 超时或出错时返回 false。 */
bool ins_drdy_wait_gyro(uint32_t timeout_ms, uint32_t *gyro_cycles_out);

/* 原子读取并清除挂起的硬件加速度计 DRDY 标志（400 Hz PC4 EXTI 置位）。 */
bool ins_drdy_take_accel(void);

#endif /* INS_DRDY_H */
