#ifndef BMI088_REG_H
#define BMI088_REG_H

/* 依据 Bosch BMI088 数据手册 BST-BMI088-DS000-19 Rev 1.9 定义寄存器、位域、校验掩码与时序常量。 */

/* 芯片身份与 SPI 帧格式（§5.3.1, §5.5.1, §6.1.1, §6.1.2） */
#define BMI088_ACC_CHIP_ID_VALUE          0x1EU
#define BMI088_GYRO_CHIP_ID_VALUE         0x0FU
#define BMI088_SPI_READ_BIT               0x80U
#define BMI088_SPI_FILL_BYTE              0x55U
#define BMI088_ACC_READ_OFFSET            2U /* 地址字节 + 1 字节哑字节 */
#define BMI088_GYRO_READ_OFFSET           1U /* 仅地址字节 */

/* 命令字节（§4.9.3.4, §5.3.22, §5.5.8, §5.5.14） */
#define BMI088_SOFT_RESET_CMD             0xB6U
#define BMI088_ACC_FIFO_RESET_CMD         0xB0U
#define BMI088_GYRO_BIST_TRIG_CMD         0x01U

/* 硬件时序常量，单位微秒（§3, §4.1.2, §4.6.1, §5.3.22, §5.5.8, §6.1, 表 2/3/12） */
#define BMI088_ACC_SOFTRESET_US           1000U
#define BMI088_GYRO_SOFTRESET_US          30000U
#define BMI088_GYRO_POWER_MODE_US         30000U
#define BMI088_ACC_NORMAL_STARTUP_US      450U
#define BMI088_ACC_POWER_UP_US            1000U
#define BMI088_WRITE_SYNC_NORMAL_US       2U
#define BMI088_WRITE_SYNC_SUSPEND_US      1000U
#define BMI088_ACC_ST_CONFIG_SETTLE_US    2000U
#define BMI088_ACC_ST_SETTLE_US           50000U
#define BMI088_GYRO_BIST_POLL_US          1000U
#define BMI088_GYRO_BIST_MAX_POLLS        100U
#define BMI088_ACC_REST_RETRY_US          20000U
#define BMI088_ACC_REST_MAX_ATTEMPTS      50U

/* 物理换算常量（ISO 80000-3 与 §5.3.4, §5.3.5, §5.3.7, §5.5.2） */
#define BMI088_SAMPLE_FS_LSB_INT          32768
#define BMI088_SAMPLE_FS_LSB              32768.0f
#define BMI088_GRAVITY_MPS2               9.80665f
#define BMI088_DEG_TO_RAD                 0.01745329252f
#define BMI088_TEMP_FACTOR                0.125f
#define BMI088_TEMP_OFFSET                23.0f
#define BMI088_TEMP_INVALID_MSB           0x80U
#define BMI088_SENSORTIME_TICK_NUM_US     625ULL
#define BMI088_SENSORTIME_TICK_DEN_US     16ULL

/* 加速度计自检阈值，单位 mg（§4.6.1 表 9） */
#define BMI088_ACC_ST_MIN_DIFF_XY_MG      1000
#define BMI088_ACC_ST_MIN_DIFF_Z_MG       500
#define BMI088_ACC_ST_STATIC_TOL_MG       300

/* ================= 加速度计寄存器地址（§5.2） ================= */
#define BMI088_ACC_CHIP_ID                0x00U
#define BMI088_ACC_ERR_REG                0x02U
#define BMI088_ACC_STATUS                 0x03U
#define BMI088_ACC_XOUT_L                 0x12U
#define BMI088_ACC_XOUT_M                 0x13U
#define BMI088_ACC_YOUT_L                 0x14U
#define BMI088_ACC_YOUT_M                 0x15U
#define BMI088_ACC_ZOUT_L                 0x16U
#define BMI088_ACC_ZOUT_M                 0x17U
#define BMI088_ACC_SENSORTIME_0           0x18U
#define BMI088_ACC_SENSORTIME_1           0x19U
#define BMI088_ACC_SENSORTIME_2           0x1AU
#define BMI088_ACC_INT_STAT_1             0x1DU
#define BMI088_ACC_TEMP_MSB               0x22U
#define BMI088_ACC_TEMP_LSB               0x23U
#define BMI088_ACC_CONF                   0x40U
#define BMI088_ACC_RANGE                  0x41U
#define BMI088_ACC_INT1_IO_CTRL           0x53U
#define BMI088_ACC_INT2_IO_CTRL           0x54U
#define BMI088_ACC_INT_MAP_DATA           0x58U
#define BMI088_ACC_SELF_TEST              0x6DU
#define BMI088_ACC_PWR_CONF               0x7CU
#define BMI088_ACC_PWR_CTRL               0x7DU
#define BMI088_ACC_SOFTRESET              0x7EU

/* 加速度计状态与错误位（§5.3.2, §5.3.3） */
#define BMI088_ACC_ERR_FATAL_MASK         0x01U
#define BMI088_ACC_ERR_CODE_SHIFT         2U
#define BMI088_ACC_ERR_CODE_MASK          0x07U
#define BMI088_ACC_DRDY_MASK              0x80U

/* ACC_CONF（0x40, §5.3.10）：bit7 必须为 1，[6:4] 带宽，[3:0] ODR */
#define BMI088_ACC_CONF_MUST_SET          0x80U
#define BMI088_ACC_BWP_OSR4               0x00U
#define BMI088_ACC_BWP_OSR2               0x10U
#define BMI088_ACC_BWP_NORMAL             0x20U
#define BMI088_ACC_ODR_12_5_HZ            0x05U
#define BMI088_ACC_ODR_25_HZ              0x06U
#define BMI088_ACC_ODR_50_HZ              0x07U
#define BMI088_ACC_ODR_100_HZ             0x08U
#define BMI088_ACC_ODR_200_HZ             0x09U
#define BMI088_ACC_ODR_400_HZ             0x0AU
#define BMI088_ACC_ODR_800_HZ             0x0BU
#define BMI088_ACC_ODR_1600_HZ            0x0CU
/* §4.6.1 自检强制配置：±24g、Normal(norm_avg4) 与 1600 Hz，即 0x80 | 0x20 | 0x0C = 0xAC。 */
#define BMI088_ACC_ST_CONF_VALUE          (BMI088_ACC_CONF_MUST_SET | BMI088_ACC_BWP_NORMAL | BMI088_ACC_ODR_1600_HZ)

/* ACC_RANGE（0x41, §5.3.11） */
#define BMI088_ACC_RANGE_3G               0x00U
#define BMI088_ACC_RANGE_6G               0x01U /* 复位默认值 */
#define BMI088_ACC_RANGE_12G              0x02U
#define BMI088_ACC_RANGE_24G              0x03U

/* INT1_IO_CTRL / INT2_IO_CTRL（0x53/0x54, §5.3.16/17）与 INT_MAP_DATA（0x58, §5.3.18） */
#define BMI088_ACC_INT_OUT_EN             0x08U
#define BMI088_ACC_INT_OD                 0x04U
#define BMI088_ACC_INT_PP                 0x00U
#define BMI088_ACC_INT_ACTIVE_HIGH        0x02U
#define BMI088_ACC_INT_ACTIVE_LOW         0x00U
#define BMI088_ACC_INT1_DRDY_MAP          0x04U
#define BMI088_ACC_INT2_DRDY_MAP          0x40U

/* ACC_SELF_TEST（0x6D, §5.3.19）与电源控制（0x7C/0x7D, §5.3.20/21） */
#define BMI088_ACC_SELF_TEST_OFF          0x00U
#define BMI088_ACC_SELF_TEST_POS          0x0DU
#define BMI088_ACC_SELF_TEST_NEG          0x09U
#define BMI088_ACC_PWR_ACTIVE             0x00U
#define BMI088_ACC_PWR_SUSPEND            0x03U
#define BMI088_ACC_PWR_CTRL_OFF           0x00U
#define BMI088_ACC_PWR_CTRL_ON            0x04U

/* 加速度计寄存器功能位校验掩码（§5.1：回读校验须屏蔽保留位） */
#define BMI088_ACC_MASK_CONF              0xFFU
#define BMI088_ACC_MASK_RANGE             0x03U
#define BMI088_ACC_MASK_INT_IO            0x1EU
#define BMI088_ACC_MASK_INT_MAP           0x77U
#define BMI088_ACC_MASK_PWR_CONF          0xFFU
#define BMI088_ACC_MASK_PWR_CTRL          0xFFU

/* ================= 陀螺仪寄存器地址（§5.4） ================= */
#define BMI088_GYRO_CHIP_ID               0x00U
#define BMI088_GYRO_XOUT_L                0x02U
#define BMI088_GYRO_XOUT_H                0x03U
#define BMI088_GYRO_YOUT_L                0x04U
#define BMI088_GYRO_YOUT_H                0x05U
#define BMI088_GYRO_ZOUT_L                0x06U
#define BMI088_GYRO_ZOUT_H                0x07U
#define BMI088_GYRO_INT_STAT_1            0x0AU
#define BMI088_GYRO_RANGE                 0x0FU
#define BMI088_GYRO_BANDWIDTH             0x10U
#define BMI088_GYRO_LPM1                  0x11U
#define BMI088_GYRO_SOFTRESET             0x14U
#define BMI088_GYRO_CTRL                  0x15U
#define BMI088_GYRO_INT3_INT4_IO_CONF     0x16U
#define BMI088_GYRO_INT3_INT4_IO_MAP      0x18U
#define BMI088_GYRO_SELF_TEST             0x3CU

/* GYRO_RANGE（0x0F, §5.5.5） */
#define BMI088_GYRO_RANGE_2000            0x00U
#define BMI088_GYRO_RANGE_1000            0x01U
#define BMI088_GYRO_RANGE_500             0x02U
#define BMI088_GYRO_RANGE_250             0x03U
#define BMI088_GYRO_RANGE_125             0x04U

/* GYRO_BANDWIDTH（0x10, §5.5.6）：bit7 只读恒为 1 */
#define BMI088_GYRO_BW_MUST_SET           0x80U
#define BMI088_GYRO_ODR_2000_BW_532       0x00U
#define BMI088_GYRO_ODR_2000_BW_230       0x01U
#define BMI088_GYRO_ODR_1000_BW_116       0x02U
#define BMI088_GYRO_ODR_400_BW_47         0x03U
#define BMI088_GYRO_ODR_200_BW_23         0x04U
#define BMI088_GYRO_ODR_100_BW_12         0x05U
#define BMI088_GYRO_ODR_200_BW_64         0x06U
#define BMI088_GYRO_ODR_100_BW_32         0x07U

/* GYRO_LPM1（0x11, §5.5.7）与中断配置（0x15/0x16/0x18, §5.5.9~11） */
#define BMI088_GYRO_LPM1_NORMAL           0x00U
#define BMI088_GYRO_LPM1_SUSPEND          0x80U
#define BMI088_GYRO_LPM1_DEEP_SUSPEND     0x20U
#define BMI088_GYRO_CTRL_DRDY_OFF         0x00U
#define BMI088_GYRO_CTRL_DRDY_ON          0x80U
#define BMI088_GYRO_INT4_OD               0x08U
#define BMI088_GYRO_INT4_PP               0x00U
#define BMI088_GYRO_INT4_ACTIVE_HIGH      0x04U
#define BMI088_GYRO_INT4_ACTIVE_LOW       0x00U
#define BMI088_GYRO_INT3_OD               0x02U
#define BMI088_GYRO_INT3_PP               0x00U
#define BMI088_GYRO_INT3_ACTIVE_HIGH      0x01U
#define BMI088_GYRO_INT3_ACTIVE_LOW       0x00U
#define BMI088_GYRO_MAP_DRDY_OFF          0x00U
#define BMI088_GYRO_MAP_DRDY_INT3         0x01U
#define BMI088_GYRO_MAP_DRDY_INT4         0x80U

/* GYRO_SELF_TEST（0x3C, §5.5.14） */
#define BMI088_GYRO_ST_RATE_OK_MASK       0x10U
#define BMI088_GYRO_ST_BIST_FAIL_MASK     0x04U
#define BMI088_GYRO_ST_BIST_RDY_MASK      0x02U

/* 陀螺仪寄存器功能位校验掩码（§5.1） */
#define BMI088_GYRO_MASK_RANGE            0xFFU
#define BMI088_GYRO_MASK_BW               0x87U
#define BMI088_GYRO_MASK_LPM1             0xFFU
#define BMI088_GYRO_MASK_CTRL             0xC0U
#define BMI088_GYRO_MASK_INT_CONF         0x0FU
#define BMI088_GYRO_MASK_INT_MAP          0xA5U

#endif /* BMI088_REG_H */
