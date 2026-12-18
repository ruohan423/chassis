#ifndef BMI088_DRIVER_H
#define BMI088_DRIVER_H

#include <stdbool.h>
#include <stdint.h>

/* 驱动错误码：0 表示成功，兼容主函数既有 while (BMI088_init()) 启动判据。 */
typedef enum
{
    BMI088_OK = 0,
    BMI088_ERR_BUS,
    BMI088_ERR_ACC_CHIP_ID,
    BMI088_ERR_GYRO_CHIP_ID,
    BMI088_ERR_VERIFY,
    BMI088_ERR_ACC_FAULT,
    BMI088_ERR_GYRO_BIST_FAIL,
    BMI088_ERR_GYRO_BIST_TIMEOUT,
    BMI088_ERR_ACC_NOT_AT_REST,
    BMI088_ERR_ACC_ST_FAIL,
    BMI088_ERR_INVALID_TEMP,
    BMI088_ERR_NOT_READY,
    BMI088_ERR_INVALID_ARG
} bmi088_err_t;

typedef enum
{
    BMI088_DEV_ACCEL = 0,
    BMI088_DEV_GYRO
} bmi088_dev_t;

/* 加速度计三阶电源状态：Disabled <-> PowerSave <-> Normal（§4.1.1, §5.3.20/21）。 */
typedef enum
{
    BMI088_ACC_PWR_UNKNOWN = 0,
    BMI088_ACC_PWR_DISABLED,
    BMI088_ACC_PWR_SAVE,
    BMI088_ACC_PWR_NORMAL
} bmi088_acc_pwr_t;

/* 陀螺仪电源状态：禁止 Suspend 与 DeepSuspend 直切（§4.1.2, §5.5.7）。 */
typedef enum
{
    BMI088_GYRO_PWR_UNKNOWN = 0,
    BMI088_GYRO_PWR_NORMAL,
    BMI088_GYRO_PWR_SUSPEND,
    BMI088_GYRO_PWR_DEEP_SUSPEND
} bmi088_gyro_pwr_t;

/* 单次三轴物理量样本：陀螺仪为 rad/s，加速度计为 m/s²；saturated 标记原始 LSB 触及 ±32767/-32768 满量程。 */
typedef struct
{
    float data[3];
    bool saturated;
} bmi088_sample_t;

/* 驱动初始化入口：执行上电等待、软复位、SPI 激活、ChipID 校验、陀螺仪 BIST、寄存器回读校验与错误寄存器检查。
 * run_accel_selftest 为 true 时额外执行 §4.6.1 加速度计机械自检（要求器件处于静态 1g±300mg）。 */
bmi088_err_t bmi088_init(bool run_accel_selftest);
uint8_t BMI088_init(void);

bool bmi088_is_live(void);
bmi088_err_t bmi088_soft_reset(bmi088_dev_t dev);
bmi088_err_t bmi088_set_accel_power(bmi088_acc_pwr_t target);
bmi088_err_t bmi088_set_gyro_power(bmi088_gyro_pwr_t target);

/* 运行期采样接口：失败时不覆写调用方输出缓冲。 */
bmi088_err_t bmi088_read_gyro(bmi088_sample_t *out);
bmi088_err_t bmi088_accel_drdy(bool *ready);
bmi088_err_t bmi088_read_accel(bmi088_sample_t *out);
bmi088_err_t bmi088_read_temp(float *temp_c);
bmi088_err_t bmi088_read_time(uint32_t *time_us);
bmi088_err_t bmi088_gyro_rate_ok(bool *ok);

#endif /* BMI088_DRIVER_H */
