#include "bmi088_driver.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

#include "bmi088_middleware.h"
#include "bmi088_reg.h"

/* 最大单次 SPI 事务长度：陀螺仪 1 字节地址 + 8 字节突发（0x00~0x07）= 9 字节。 */
#define BMI088_MAX_XFER_LEN 9U

typedef enum
{
    ACCEL_LINK_UNESTABLISHED = 0,
    ACCEL_LINK_SPI
} accel_link_t;

typedef struct
{
    accel_link_t accel_link;
    bmi088_acc_pwr_t accel_power;
    bmi088_gyro_pwr_t gyro_power;
    bool accel_configured;
    bool gyro_configured;
    uint8_t accel_range;
    uint8_t gyro_range;
    uint8_t last_acc_err;
    uint8_t last_verify_reg;
    uint8_t last_verify_wrote;
    uint8_t last_verify_read;
} bmi088_state_t;

typedef struct
{
    bmi088_dev_t dev;
    uint8_t reg;
    uint8_t val;
    uint8_t mask;
} reg_cfg_t;

static bmi088_state_t drv;

/* 默认抗振平衡配置：与 VQF 1000 Hz 陀螺 + 400 Hz 加速度采样周期及板级 FALLING EXTI 接线一致。
 * 加速度计选用 OSR4（400 Hz ODR 下 -3 dB 带宽约 40 Hz），增强高频机械振动抗混叠能力。 */
static const reg_cfg_t accel_cfg_table[] = {
    {BMI088_DEV_ACCEL, BMI088_ACC_CONF,
     BMI088_ACC_CONF_MUST_SET | BMI088_ACC_BWP_OSR4 | BMI088_ACC_ODR_400_HZ, BMI088_ACC_MASK_CONF},
    {BMI088_DEV_ACCEL, BMI088_ACC_RANGE, BMI088_ACC_RANGE_24G, BMI088_ACC_MASK_RANGE},
    {BMI088_DEV_ACCEL, BMI088_ACC_INT1_IO_CTRL,
     BMI088_ACC_INT_OUT_EN | BMI088_ACC_INT_PP | BMI088_ACC_INT_ACTIVE_LOW, BMI088_ACC_MASK_INT_IO},
    {BMI088_DEV_ACCEL, BMI088_ACC_INT2_IO_CTRL, 0x00U, BMI088_ACC_MASK_INT_IO},
    {BMI088_DEV_ACCEL, BMI088_ACC_INT_MAP_DATA, BMI088_ACC_INT1_DRDY_MAP, BMI088_ACC_MASK_INT_MAP},
};

static const reg_cfg_t gyro_cfg_table[] = {
    {BMI088_DEV_GYRO, BMI088_GYRO_RANGE, BMI088_GYRO_RANGE_2000, BMI088_GYRO_MASK_RANGE},
    {BMI088_DEV_GYRO, BMI088_GYRO_BANDWIDTH,
     BMI088_GYRO_BW_MUST_SET | BMI088_GYRO_ODR_1000_BW_116, BMI088_GYRO_MASK_BW},
    {BMI088_DEV_GYRO, BMI088_GYRO_CTRL, BMI088_GYRO_CTRL_DRDY_ON, BMI088_GYRO_MASK_CTRL},
    {BMI088_DEV_GYRO, BMI088_GYRO_INT3_INT4_IO_CONF,
     BMI088_GYRO_INT4_PP | BMI088_GYRO_INT4_ACTIVE_LOW | BMI088_GYRO_INT3_PP | BMI088_GYRO_INT3_ACTIVE_LOW,
     BMI088_GYRO_MASK_INT_CONF},
    {BMI088_DEV_GYRO, BMI088_GYRO_INT3_INT4_IO_MAP, BMI088_GYRO_MAP_DRDY_INT3, BMI088_GYRO_MASK_INT_MAP},
};

static uint32_t write_sync_us(bmi088_dev_t dev)
{
    const bool acquiring = (dev == BMI088_DEV_ACCEL)
                               ? (drv.accel_power == BMI088_ACC_PWR_NORMAL)
                               : (drv.gyro_power == BMI088_GYRO_PWR_NORMAL);
    return acquiring ? BMI088_WRITE_SYNC_NORMAL_US : BMI088_WRITE_SYNC_SUSPEND_US;
}

static uint32_t settle_after_write(uint32_t transition_us, bmi088_dev_t dev)
{
    const uint32_t sync_us = write_sync_us(dev);
    return (sync_us > transition_us) ? sync_us : transition_us;
}

static int32_t accel_full_scale_mg(uint8_t range_reg)
{
    switch (range_reg & BMI088_ACC_MASK_RANGE)
    {
        case BMI088_ACC_RANGE_3G:  return 3000;
        case BMI088_ACC_RANGE_6G:  return 6000;
        case BMI088_ACC_RANGE_12G: return 12000;
        default:                   return 24000;
    }
}

static float accel_scale_mps2(uint8_t range_reg)
{
    return ((float)accel_full_scale_mg(range_reg) * 0.001f * BMI088_GRAVITY_MPS2) / BMI088_SAMPLE_FS_LSB;
}

static float gyro_scale_rads(uint8_t range_reg)
{
    float fs_dps;

    switch (range_reg)
    {
        case BMI088_GYRO_RANGE_1000: fs_dps = 1000.0f; break;
        case BMI088_GYRO_RANGE_500:  fs_dps = 500.0f; break;
        case BMI088_GYRO_RANGE_250:  fs_dps = 250.0f; break;
        case BMI088_GYRO_RANGE_125:  fs_dps = 125.0f; break;
        default:                     fs_dps = 2000.0f; break;
    }
    return (fs_dps * BMI088_DEG_TO_RAD) / BMI088_SAMPLE_FS_LSB;
}

static bool bus_xfer(bmi088_dev_t dev, const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    return (dev == BMI088_DEV_ACCEL)
               ? bmi088_bus_accel_xfer(tx, rx, len)
               : bmi088_bus_gyro_xfer(tx, rx, len);
}

static bmi088_err_t write_reg_raw(bmi088_dev_t dev, uint8_t reg, uint8_t val)
{
    const uint8_t tx[2] = {(uint8_t)(reg & 0x7FU), val};
    uint8_t rx[2];

    return bus_xfer(dev, tx, rx, 2U) ? BMI088_OK : BMI088_ERR_BUS;
}

static bmi088_err_t read_burst(bmi088_dev_t dev, uint8_t reg, uint8_t *payload, uint16_t payload_len)
{
    const uint16_t offset = (dev == BMI088_DEV_ACCEL) ? BMI088_ACC_READ_OFFSET : BMI088_GYRO_READ_OFFSET;
    const uint16_t total = (uint16_t)(offset + payload_len);
    uint8_t tx[BMI088_MAX_XFER_LEN];
    uint8_t rx[BMI088_MAX_XFER_LEN];

    if (total > BMI088_MAX_XFER_LEN)
    {
        return BMI088_ERR_INVALID_ARG;
    }

    memset(tx, BMI088_SPI_FILL_BYTE, total);
    tx[0] = (uint8_t)(reg | BMI088_SPI_READ_BIT);
    if (!bus_xfer(dev, tx, rx, total))
    {
        return BMI088_ERR_BUS;
    }

    memcpy(payload, &rx[offset], payload_len);
    return BMI088_OK;
}

static bmi088_err_t read_reg(bmi088_dev_t dev, uint8_t reg, uint8_t *val)
{
    return read_burst(dev, reg, val, 1U);
}

static bmi088_err_t write_and_verify(const reg_cfg_t *cfg)
{
    uint8_t readback = 0U;
    bmi088_err_t err = write_reg_raw(cfg->dev, cfg->reg, cfg->val);

    if (err != BMI088_OK)
    {
        return err;
    }

    bmi088_delay_us(write_sync_us(cfg->dev));
    if (cfg->mask == 0U)
    {
        return BMI088_OK;
    }

    err = read_reg(cfg->dev, cfg->reg, &readback);
    if (err != BMI088_OK)
    {
        return err;
    }

    if ((readback & cfg->mask) != (cfg->val & cfg->mask))
    {
        drv.last_verify_reg = cfg->reg;
        drv.last_verify_wrote = (uint8_t)(cfg->val & cfg->mask);
        drv.last_verify_read = (uint8_t)(readback & cfg->mask);
        return BMI088_ERR_VERIFY;
    }
    return BMI088_OK;
}

/* 第 3 章：加速度计上电与软复位后处于 I2C 帧模式，需发一次哑读产生 CSB1 上升沿以切入 SPI 帧模式。 */
static bmi088_err_t establish_accel_link(void)
{
    uint8_t dummy = 0U;

    if (drv.accel_link == ACCEL_LINK_SPI)
    {
        return BMI088_OK;
    }
    if (read_reg(BMI088_DEV_ACCEL, BMI088_ACC_CHIP_ID, &dummy) != BMI088_OK)
    {
        return BMI088_ERR_BUS;
    }
    drv.accel_link = ACCEL_LINK_SPI;
    return BMI088_OK;
}

static void decode_vec3(const uint8_t payload[6], int16_t raw[3], bool *saturated)
{
    bool sat = false;

    for (uint32_t i = 0U; i < 3U; ++i)
    {
        const uint16_t u = (uint16_t)payload[2U * i] | ((uint16_t)payload[2U * i + 1U] << 8U);
        raw[i] = (int16_t)u;
        if (raw[i] == INT16_MIN || raw[i] == INT16_MAX)
        {
            sat = true;
        }
    }
    if (saturated != NULL)
    {
        *saturated = sat;
    }
}

static int32_t lsb_to_mg(int16_t lsb, uint8_t range_reg)
{
    return (int32_t)(((int64_t)lsb * (int64_t)accel_full_scale_mg(range_reg)) / BMI088_SAMPLE_FS_LSB_INT);
}

static int32_t raw_magnitude_mg(const int16_t raw[3], uint8_t range_reg)
{
    int64_t sum_sq = 0;

    for (uint32_t i = 0U; i < 3U; ++i)
    {
        const int64_t mg = lsb_to_mg(raw[i], range_reg);
        sum_sq += mg * mg;
    }
    if (sum_sq <= 0)
    {
        return 0;
    }

    int64_t guess = sum_sq;
    int64_t next = (guess + 1) / 2;
    while (next < guess)
    {
        guess = next;
        next = (guess + sum_sq / guess) / 2;
    }
    return (int32_t)guess;
}

/* §4.6.2：触发陀螺仪内置逻辑自检并有界轮询 bist_rdy，不涉及机械偏转且不改配置。 */
static bmi088_err_t exec_gyro_bist(void)
{
    bmi088_err_t err = write_reg_raw(BMI088_DEV_GYRO, BMI088_GYRO_SELF_TEST, BMI088_GYRO_BIST_TRIG_CMD);
    if (err != BMI088_OK)
    {
        return err;
    }
    bmi088_delay_us(write_sync_us(BMI088_DEV_GYRO));

    for (uint32_t poll = 0U; poll <= BMI088_GYRO_BIST_MAX_POLLS; ++poll)
    {
        uint8_t st = 0U;
        err = read_reg(BMI088_DEV_GYRO, BMI088_GYRO_SELF_TEST, &st);
        if (err != BMI088_OK)
        {
            return err;
        }
        if ((st & BMI088_GYRO_ST_BIST_RDY_MASK) != 0U)
        {
            const bool bist_ok = (st & BMI088_GYRO_ST_BIST_FAIL_MASK) == 0U;
            const bool rate_ok = (st & BMI088_GYRO_ST_RATE_OK_MASK) != 0U;
            return (bist_ok && rate_ok) ? BMI088_OK : BMI088_ERR_GYRO_BIST_FAIL;
        }
        if (poll < BMI088_GYRO_BIST_MAX_POLLS)
        {
            bmi088_delay_us(BMI088_GYRO_BIST_POLL_US);
        }
    }
    return BMI088_ERR_GYRO_BIST_TIMEOUT;
}

/* §4.6.1 完整 13 步加速度计自检（静态前提 + ±24g/0xAC + 正负激励 + 表 9 差值判据 + 强制软复位）。 */
static bmi088_err_t exec_accel_selftest(void)
{
    uint8_t payload[6];
    int16_t raw[3];
    int32_t pos_mg[3];
    int32_t neg_mg[3];
    bool at_rest = false;
    bmi088_err_t err;

    /* 前提检查按当前真实量程（复位默认 ±6g）换算，避免误按目标 ±24g 放大 4 倍。 */
    for (uint32_t attempt = 0U; attempt < BMI088_ACC_REST_MAX_ATTEMPTS; ++attempt)
    {
        err = read_burst(BMI088_DEV_ACCEL, BMI088_ACC_XOUT_L, payload, 6U);
        if (err != BMI088_OK)
        {
            return err;
        }
        decode_vec3(payload, raw, NULL);
        int32_t dev = raw_magnitude_mg(raw, drv.accel_range) - 1000;
        if (dev < 0)
        {
            dev = -dev;
        }
        if (dev <= BMI088_ACC_ST_STATIC_TOL_MG)
        {
            at_rest = true;
            break;
        }
        bmi088_delay_us(BMI088_ACC_REST_RETRY_US);
    }
    if (!at_rest)
    {
        return BMI088_ERR_ACC_NOT_AT_REST;
    }

    /* 步骤 1~3：设 ±24g、ACC_CONF = 0xAC 并等待 > 2 ms。 */
    err = write_reg_raw(BMI088_DEV_ACCEL, BMI088_ACC_RANGE, BMI088_ACC_RANGE_24G);
    if (err != BMI088_OK) return err;
    bmi088_delay_us(write_sync_us(BMI088_DEV_ACCEL));

    err = write_reg_raw(BMI088_DEV_ACCEL, BMI088_ACC_CONF, BMI088_ACC_ST_CONF_VALUE);
    if (err != BMI088_OK) return err;
    bmi088_delay_us(write_sync_us(BMI088_DEV_ACCEL));
    bmi088_delay_us(BMI088_ACC_ST_CONFIG_SETTLE_US);

    /* 步骤 4~6：正向激励 0x0D，等待 > 50 ms 后读取响应。 */
    err = write_reg_raw(BMI088_DEV_ACCEL, BMI088_ACC_SELF_TEST, BMI088_ACC_SELF_TEST_POS);
    if (err != BMI088_OK) return err;
    bmi088_delay_us(write_sync_us(BMI088_DEV_ACCEL));
    bmi088_delay_us(BMI088_ACC_ST_SETTLE_US);

    err = read_burst(BMI088_DEV_ACCEL, BMI088_ACC_XOUT_L, payload, 6U);
    if (err != BMI088_OK) return err;
    decode_vec3(payload, raw, NULL);
    for (uint32_t i = 0U; i < 3U; ++i)
    {
        pos_mg[i] = lsb_to_mg(raw[i], BMI088_ACC_RANGE_24G);
    }

    /* 步骤 7~9：负向激励 0x09，等待 > 50 ms 后读取响应。 */
    err = write_reg_raw(BMI088_DEV_ACCEL, BMI088_ACC_SELF_TEST, BMI088_ACC_SELF_TEST_NEG);
    if (err != BMI088_OK) return err;
    bmi088_delay_us(write_sync_us(BMI088_DEV_ACCEL));
    bmi088_delay_us(BMI088_ACC_ST_SETTLE_US);

    err = read_burst(BMI088_DEV_ACCEL, BMI088_ACC_XOUT_L, payload, 6U);
    if (err != BMI088_OK) return err;
    decode_vec3(payload, raw, NULL);
    for (uint32_t i = 0U; i < 3U; ++i)
    {
        neg_mg[i] = lsb_to_mg(raw[i], BMI088_ACC_RANGE_24G);
    }

    /* 步骤 10 & 12 & 13：关闭自检等待 > 50 ms，再执行手册要求的软复位。 */
    err = write_reg_raw(BMI088_DEV_ACCEL, BMI088_ACC_SELF_TEST, BMI088_ACC_SELF_TEST_OFF);
    if (err != BMI088_OK) return err;
    bmi088_delay_us(write_sync_us(BMI088_DEV_ACCEL));
    bmi088_delay_us(BMI088_ACC_ST_SETTLE_US);

    err = bmi088_soft_reset(BMI088_DEV_ACCEL);
    if (err != BMI088_OK) return err;

    /* 步骤 11：表 9 差值判据（X/Y >= 1000 mg，Z >= 500 mg）。 */
    if ((pos_mg[0] - neg_mg[0]) < BMI088_ACC_ST_MIN_DIFF_XY_MG
        || (pos_mg[1] - neg_mg[1]) < BMI088_ACC_ST_MIN_DIFF_XY_MG
        || (pos_mg[2] - neg_mg[2]) < BMI088_ACC_ST_MIN_DIFF_Z_MG)
    {
        return BMI088_ERR_ACC_ST_FAIL;
    }
    return BMI088_OK;
}

bool bmi088_is_live(void)
{
    return drv.accel_link == ACCEL_LINK_SPI
        && drv.accel_power == BMI088_ACC_PWR_NORMAL
        && drv.gyro_power == BMI088_GYRO_PWR_NORMAL
        && drv.accel_configured
        && drv.gyro_configured;
}

bmi088_err_t bmi088_soft_reset(bmi088_dev_t dev)
{
    const uint8_t reg = (dev == BMI088_DEV_ACCEL) ? BMI088_ACC_SOFTRESET : BMI088_GYRO_SOFTRESET;
    const uint32_t reset_us = (dev == BMI088_DEV_ACCEL) ? BMI088_ACC_SOFTRESET_US : BMI088_GYRO_SOFTRESET_US;

    if (write_reg_raw(dev, reg, BMI088_SOFT_RESET_CMD) != BMI088_OK)
    {
        if (dev == BMI088_DEV_ACCEL)
        {
            drv.accel_power = BMI088_ACC_PWR_UNKNOWN;
            drv.accel_configured = false;
        }
        else
        {
            drv.gyro_power = BMI088_GYRO_PWR_UNKNOWN;
            drv.gyro_configured = false;
        }
        return BMI088_ERR_BUS;
    }

    if (dev == BMI088_DEV_ACCEL)
    {
        /* 保守策略：软复位后重新执行哑读建立 SPI 帧模式，寄存器回到复位值（±6g、关闭）。 */
        drv.accel_link = ACCEL_LINK_UNESTABLISHED;
        drv.accel_power = BMI088_ACC_PWR_DISABLED;
        drv.accel_configured = false;
        drv.accel_range = BMI088_ACC_RANGE_6G;
    }
    else
    {
        /* §4.1.2：陀螺仪软复位后 30 ms 内须保持整条共享 SPI 总线静默。 */
        drv.gyro_power = BMI088_GYRO_PWR_NORMAL;
        drv.gyro_configured = false;
        drv.gyro_range = BMI088_GYRO_RANGE_2000;
    }

    bmi088_delay_us(settle_after_write(reset_us, dev));
    return BMI088_OK;
}

bmi088_err_t bmi088_set_accel_power(bmi088_acc_pwr_t target)
{
    if (target == BMI088_ACC_PWR_UNKNOWN)
    {
        return BMI088_ERR_INVALID_ARG;
    }
    if (drv.accel_link != ACCEL_LINK_SPI || drv.accel_power == BMI088_ACC_PWR_UNKNOWN)
    {
        return BMI088_ERR_NOT_READY;
    }

    /* 沿 Disabled <-> PowerSave <-> Normal 阶梯单寄存器步进，避免 ACC_PWR_CONF 残留 0x00。 */
    while (drv.accel_power != target)
    {
        uint8_t reg;
        uint8_t val;
        uint32_t trans_us;
        bmi088_acc_pwr_t next_pwr;

        if (drv.accel_power == BMI088_ACC_PWR_DISABLED)
        {
            reg = BMI088_ACC_PWR_CTRL;
            val = BMI088_ACC_PWR_CTRL_ON;
            next_pwr = BMI088_ACC_PWR_SAVE;
            trans_us = BMI088_ACC_NORMAL_STARTUP_US;
        }
        else if (drv.accel_power == BMI088_ACC_PWR_SAVE && target == BMI088_ACC_PWR_DISABLED)
        {
            reg = BMI088_ACC_PWR_CTRL;
            val = BMI088_ACC_PWR_CTRL_OFF;
            next_pwr = BMI088_ACC_PWR_DISABLED;
            trans_us = BMI088_WRITE_SYNC_NORMAL_US;
        }
        else if (drv.accel_power == BMI088_ACC_PWR_SAVE)
        {
            reg = BMI088_ACC_PWR_CONF;
            val = BMI088_ACC_PWR_ACTIVE;
            next_pwr = BMI088_ACC_PWR_NORMAL;
            trans_us = BMI088_ACC_POWER_UP_US;
        }
        else
        {
            reg = BMI088_ACC_PWR_CONF;
            val = BMI088_ACC_PWR_SUSPEND;
            next_pwr = BMI088_ACC_PWR_SAVE;
            trans_us = BMI088_WRITE_SYNC_NORMAL_US;
        }

        if (write_reg_raw(BMI088_DEV_ACCEL, reg, val) != BMI088_OK)
        {
            drv.accel_power = BMI088_ACC_PWR_UNKNOWN;
            drv.accel_configured = false;
            return BMI088_ERR_BUS;
        }
        drv.accel_power = next_pwr;
        bmi088_delay_us(settle_after_write(trans_us, BMI088_DEV_ACCEL));
    }
    return BMI088_OK;
}

bmi088_err_t bmi088_set_gyro_power(bmi088_gyro_pwr_t target)
{
    if (target == BMI088_GYRO_PWR_UNKNOWN)
    {
        return BMI088_ERR_INVALID_ARG;
    }
    if (drv.gyro_power == BMI088_GYRO_PWR_UNKNOWN)
    {
        return BMI088_ERR_NOT_READY;
    }

    while (drv.gyro_power != target)
    {
        bmi088_gyro_pwr_t step = target;
        uint8_t val;

        /* §5.5.7：Suspend 与 DeepSuspend 不可直切，须经由 Normal 过渡。 */
        if ((drv.gyro_power == BMI088_GYRO_PWR_SUSPEND && target == BMI088_GYRO_PWR_DEEP_SUSPEND)
            || (drv.gyro_power == BMI088_GYRO_PWR_DEEP_SUSPEND && target == BMI088_GYRO_PWR_SUSPEND))
        {
            step = BMI088_GYRO_PWR_NORMAL;
        }

        if (step == BMI088_GYRO_PWR_NORMAL)
        {
            val = BMI088_GYRO_LPM1_NORMAL;
        }
        else if (step == BMI088_GYRO_PWR_SUSPEND)
        {
            val = BMI088_GYRO_LPM1_SUSPEND;
        }
        else
        {
            val = BMI088_GYRO_LPM1_DEEP_SUSPEND;
        }

        if (write_reg_raw(BMI088_DEV_GYRO, BMI088_GYRO_LPM1, val) != BMI088_OK)
        {
            drv.gyro_power = BMI088_GYRO_PWR_UNKNOWN;
            drv.gyro_configured = false;
            return BMI088_ERR_BUS;
        }

        /* §4.1.2：退出 DeepSuspend 会丢失配置寄存器，普通 Suspend 保留配置。 */
        if (drv.gyro_power == BMI088_GYRO_PWR_DEEP_SUSPEND)
        {
            drv.gyro_configured = false;
        }
        drv.gyro_power = step;
        bmi088_delay_us(settle_after_write(BMI088_GYRO_POWER_MODE_US, BMI088_DEV_GYRO));
    }
    return BMI088_OK;
}

bmi088_err_t bmi088_init(bool run_accel_selftest)
{
    uint8_t chip_id = 0U;
    uint8_t acc_err = 0U;
    bmi088_err_t err;

    memset(&drv, 0, sizeof(drv));
    drv.accel_link = ACCEL_LINK_UNESTABLISHED;
    drv.accel_power = BMI088_ACC_PWR_DISABLED;
    drv.gyro_power = BMI088_GYRO_PWR_NORMAL;
    drv.accel_range = BMI088_ACC_RANGE_6G;
    drv.gyro_range = BMI088_GYRO_RANGE_2000;

    /* 表 3：陀螺仪上电启动时间 30 ms 主导加速度计的 1 ms。 */
    bmi088_delay_us(BMI088_GYRO_POWER_MODE_US);

    /* 无论冷启动还是 MCU 热复位，均从双器件软复位开始确保配置幂等。 */
    err = establish_accel_link();
    if (err != BMI088_OK) return err;

    err = bmi088_soft_reset(BMI088_DEV_ACCEL);
    if (err != BMI088_OK) return err;

    err = bmi088_soft_reset(BMI088_DEV_GYRO);
    if (err != BMI088_OK) return err;

    err = establish_accel_link();
    if (err != BMI088_OK) return err;

    err = read_reg(BMI088_DEV_ACCEL, BMI088_ACC_CHIP_ID, &chip_id);
    if (err != BMI088_OK) return err;
    if (chip_id != BMI088_ACC_CHIP_ID_VALUE) return BMI088_ERR_ACC_CHIP_ID;

    err = read_reg(BMI088_DEV_GYRO, BMI088_GYRO_CHIP_ID, &chip_id);
    if (err != BMI088_OK) return err;
    if (chip_id != BMI088_GYRO_CHIP_ID_VALUE) return BMI088_ERR_GYRO_CHIP_ID;

    err = bmi088_set_accel_power(BMI088_ACC_PWR_NORMAL);
    if (err != BMI088_OK) return err;

    /* 陀螺仪内置自检不依赖静止且不改配置，每次启动均执行。 */
    err = exec_gyro_bist();
    if (err != BMI088_OK) return err;

    if (run_accel_selftest)
    {
        err = exec_accel_selftest();
        if (err != BMI088_OK) return err;

        /* §4.6.1 自检完成后已软复位加速度计；同步复位陀螺仪并重建链路与电源。 */
        err = bmi088_soft_reset(BMI088_DEV_GYRO);
        if (err != BMI088_OK) return err;

        err = establish_accel_link();
        if (err != BMI088_OK) return err;

        err = bmi088_set_accel_power(BMI088_ACC_PWR_NORMAL);
        if (err != BMI088_OK) return err;
    }

    for (size_t i = 0U; i < sizeof(accel_cfg_table) / sizeof(accel_cfg_table[0]); ++i)
    {
        err = write_and_verify(&accel_cfg_table[i]);
        if (err != BMI088_OK) return err;
    }
    drv.accel_range = BMI088_ACC_RANGE_24G;
    drv.accel_configured = true;

    for (size_t i = 0U; i < sizeof(gyro_cfg_table) / sizeof(gyro_cfg_table[0]); ++i)
    {
        err = write_and_verify(&gyro_cfg_table[i]);
        if (err != BMI088_OK) return err;
    }
    drv.gyro_range = BMI088_GYRO_RANGE_2000;
    drv.gyro_configured = true;

    /* §4.6.2：陀螺配置完成后复查 rate_ok（覆盖加速度计自检触发二次陀螺软复位后的路径）。 */
    bool gyro_rate_ok = false;
    err = bmi088_gyro_rate_ok(&gyro_rate_ok);
    if (err != BMI088_OK)
    {
        drv.gyro_configured = false;
        return err;
    }
    if (!gyro_rate_ok)
    {
        drv.gyro_configured = false;
        return BMI088_ERR_GYRO_BIST_FAIL;
    }

    /* §5.3.2：检查 ACC_ERR_REG 的 fatal_err 与 error_code[4:2]。 */
    err = read_reg(BMI088_DEV_ACCEL, BMI088_ACC_ERR_REG, &acc_err);
    if (err != BMI088_OK) return err;
    drv.last_acc_err = acc_err;
    if ((acc_err & BMI088_ACC_ERR_FATAL_MASK) != 0U
        || (((acc_err >> BMI088_ACC_ERR_CODE_SHIFT) & BMI088_ACC_ERR_CODE_MASK) != 0U))
    {
        drv.accel_configured = false;
        return BMI088_ERR_ACC_FAULT;
    }

    return BMI088_OK;
}

uint8_t BMI088_init(void)
{
    return (uint8_t)bmi088_init(false);
}

bmi088_err_t bmi088_read_gyro(bmi088_sample_t *out)
{
    uint8_t payload[8];
    int16_t raw[3];
    bool sat = false;
    bmi088_err_t err;

    if (out == NULL) return BMI088_ERR_INVALID_ARG;
    if (!bmi088_is_live()) return BMI088_ERR_NOT_READY;

    /* 单次突发读 0x00~0x07：每次采样顺带校验 GYRO_CHIP_ID，防止总线脱落或片选粘连产生假角速度。 */
    err = read_burst(BMI088_DEV_GYRO, BMI088_GYRO_CHIP_ID, payload, 8U);
    if (err != BMI088_OK) return err;
    if (payload[0] != BMI088_GYRO_CHIP_ID_VALUE) return BMI088_ERR_GYRO_CHIP_ID;

    decode_vec3(&payload[2], raw, &sat);
    const float scale = gyro_scale_rads(drv.gyro_range);
    out->data[0] = (float)raw[0] * scale;
    out->data[1] = (float)raw[1] * scale;
    out->data[2] = (float)raw[2] * scale;
    out->saturated = sat;
    return BMI088_OK;
}

bmi088_err_t bmi088_accel_drdy(bool *ready)
{
    uint8_t status = 0U;
    bmi088_err_t err;

    if (ready == NULL) return BMI088_ERR_INVALID_ARG;
    if (!bmi088_is_live()) return BMI088_ERR_NOT_READY;

    err = read_reg(BMI088_DEV_ACCEL, BMI088_ACC_STATUS, &status);
    if (err != BMI088_OK) return err;

    *ready = (status & BMI088_ACC_DRDY_MASK) != 0U;
    return BMI088_OK;
}

bmi088_err_t bmi088_read_accel(bmi088_sample_t *out)
{
    uint8_t payload[6];
    int16_t raw[3];
    bool sat = false;
    bmi088_err_t err;

    if (out == NULL) return BMI088_ERR_INVALID_ARG;
    if (!bmi088_is_live()) return BMI088_ERR_NOT_READY;

    /* §4.2：从 ACC_X_LSB 起始突发读，触发硬件 MSB 影子锁存确保三轴来自同一采样时刻。 */
    err = read_burst(BMI088_DEV_ACCEL, BMI088_ACC_XOUT_L, payload, 6U);
    if (err != BMI088_OK) return err;

    decode_vec3(payload, raw, &sat);
    const float scale = accel_scale_mps2(drv.accel_range);
    out->data[0] = (float)raw[0] * scale;
    out->data[1] = (float)raw[1] * scale;
    out->data[2] = (float)raw[2] * scale;
    out->saturated = sat;
    return BMI088_OK;
}

bmi088_err_t bmi088_read_temp(float *temp_c)
{
    uint8_t payload[2];
    bmi088_err_t err;

    if (temp_c == NULL) return BMI088_ERR_INVALID_ARG;
    if (!bmi088_is_live()) return BMI088_ERR_NOT_READY;

    err = read_burst(BMI088_DEV_ACCEL, BMI088_ACC_TEMP_MSB, payload, 2U);
    if (err != BMI088_OK) return err;

    /* §5.3.7：TEMP_MSB == 0x80 表示当前温度读数无效。 */
    if (payload[0] == BMI088_TEMP_INVALID_MSB)
    {
        return BMI088_ERR_INVALID_TEMP;
    }

    int16_t raw = (int16_t)((((uint16_t)payload[0] << 3U) | ((uint16_t)payload[1] >> 5U)) & 0x07FFU);
    if (raw > 1023)
    {
        raw -= 2048;
    }
    *temp_c = (float)raw * BMI088_TEMP_FACTOR + BMI088_TEMP_OFFSET;
    return BMI088_OK;
}

bmi088_err_t bmi088_read_time(uint32_t *time_us)
{
    uint8_t payload[3];
    bmi088_err_t err;

    if (time_us == NULL) return BMI088_ERR_INVALID_ARG;
    if (!bmi088_is_live()) return BMI088_ERR_NOT_READY;

    err = read_burst(BMI088_DEV_ACCEL, BMI088_ACC_SENSORTIME_0, payload, 3U);
    if (err != BMI088_OK) return err;

    const uint32_t ticks = (uint32_t)payload[0]
                         | ((uint32_t)payload[1] << 8U)
                         | ((uint32_t)payload[2] << 16U);
    *time_us = (uint32_t)(((uint64_t)ticks * BMI088_SENSORTIME_TICK_NUM_US) / BMI088_SENSORTIME_TICK_DEN_US);
    return BMI088_OK;
}

bmi088_err_t bmi088_gyro_rate_ok(bool *ok)
{
    uint8_t st = 0U;
    bmi088_err_t err;

    if (ok == NULL) return BMI088_ERR_INVALID_ARG;
    if (!bmi088_is_live()) return BMI088_ERR_NOT_READY;

    err = read_reg(BMI088_DEV_GYRO, BMI088_GYRO_SELF_TEST, &st);
    if (err != BMI088_OK) return err;

    *ok = (st & BMI088_GYRO_ST_RATE_OK_MASK) != 0U;
    return BMI088_OK;
}
