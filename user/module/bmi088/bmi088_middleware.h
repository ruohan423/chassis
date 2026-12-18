#ifndef BMI088_MIDDLEWARE_H
#define BMI088_MIDDLEWARE_H

#include <stdbool.h>
#include <stdint.h>

/* 整帧 SPI 事务接口：内部管理片选拉低与拉高，成功返回 true，总线出错或超时返回 false。 */
bool bmi088_bus_accel_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len);
bool bmi088_bus_gyro_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len);

/* 微秒级阻塞延时，由 DWT 周期计数器实现，调度器启动前后均可安全调用。 */
void bmi088_delay_us(uint32_t us);

#endif /* BMI088_MIDDLEWARE_H */
