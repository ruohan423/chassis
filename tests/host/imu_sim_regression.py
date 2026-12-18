#!/usr/bin/env python3
"""严格 IMU 端到端仿真回归：
1. 虚拟 BMI088 硅片状态机（按 BST-BMI088-DS000-19 Rev 1.9 规范严格校验时序、电源阶梯、掩码回读、自检与故障注入）驱动真实 bmi088_driver.c；
2. 真实 VQF（VQF_MIXED_PRECISION + 官方 ARM CMSIS-DSP）六自由度物理刚体仿真（单/混合精度 IIR 截断对比、静止零偏收敛、12 rad/s 40 s 小陀螺、三轴耦合机动、DWT 实测 dt 抗抖动、DRDY 时序闭环）。
"""
from __future__ import annotations

import ctypes
import math
import random
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def locate_cmsis_dsp() -> Path:
    candidates = [
        ROOT / "Middlewares/Third_Party/CMSIS-DSP",
        Path.home() / "STM32Cube/Repository/STM32Cube_FW_F4_V1.28.3/Drivers/CMSIS/DSP",
    ]
    for path in candidates:
        if (path / "Include/arm_math.h").is_file():
            return path
    raise FileNotFoundError("未找到官方 CMSIS-DSP，请复制到 Middlewares/Third_Party/CMSIS-DSP")


CMSIS_DSP = locate_cmsis_dsp()
CMSIS_SOURCES = [
    "Source/FilteringFunctions/arm_biquad_cascade_df2T_f64.c",
    "Source/FilteringFunctions/arm_biquad_cascade_df2T_f32.c",
    "Source/FastMathFunctions/arm_atan2_f32.c",
    "Source/QuaternionMathFunctions/arm_quaternion_product_single_f32.c",
    "Source/QuaternionMathFunctions/arm_quaternion_normalize_f32.c",
    "Source/MatrixFunctions/arm_mat_init_f32.c",
    "Source/MatrixFunctions/arm_mat_mult_f32.c",
    "Source/MatrixFunctions/arm_mat_trans_f32.c",
    "Source/BasicMathFunctions/arm_dot_prod_f32.c",
    "Source/BasicMathFunctions/arm_abs_f32.c",
    "Source/BasicMathFunctions/arm_scale_f32.c",
]

# ---------------------------------------------------------------------------
# 第一部分：虚拟 BMI088 硅片测试夹具（直接编译并测试真实 user/module/bmi088/bmi088_driver.c）
# ---------------------------------------------------------------------------
BMI088_SIM_HARNESS = r'''
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "bmi088_middleware.h"
#include "bmi088_driver.h"
#include "bmi088_reg.h"

/* 严格模拟 BMI088 Rev 1.9 双裸片硅片状态机，违背手册时序或寄存器规则将直接断言或按真芯片行为丢写。 */
typedef struct
{
    uint64_t time_us;
    uint64_t por_time_us;
    uint64_t bus_quiet_until_us;

    bool acc_spi_mode;
    bool acc_enabled;
    bool acc_active;
    uint64_t acc_last_write_us;
    bool acc_write_dropped;
    uint8_t acc_regs[128];
    int16_t acc_raw[3];
    bool acc_drdy;
    uint8_t temp_msb;
    uint8_t temp_lsb;
    uint32_t sensortime_ticks;

    uint8_t gyro_lpm1;
    uint64_t gyro_last_write_us;
    bool gyro_write_dropped;
    uint8_t gyro_regs[128];
    int16_t gyro_raw[3];
    uint32_t gyro_bist_polls_left;
    bool gyro_bist_force_fail;
    bool gyro_bist_force_timeout;
    bool gyro_rate_ok;
    bool gyro_drop_rate_ok_on_second_reset;

    /* 故障注入与观测计数器 */
    bool fail_next_bus;
    bool corrupt_gyro_id_once;
    bool corrupt_verify_acc_conf;
    bool force_acc_fatal_err;
    bool weak_acc_st_z;
    bool saw_acc_st_conf_ac;
    bool saw_acc_st_pos;
    bool saw_acc_st_neg;
    uint32_t acc_soft_resets;
    uint32_t gyro_soft_resets;
    uint32_t acc_burst_reads;
    uint32_t gyro_burst_reads;
} bmi088_silicon_t;

static bmi088_silicon_t chip;

static void silicon_reset_acc_regs(void)
{
    memset(chip.acc_regs, 0, sizeof(chip.acc_regs));
    chip.acc_regs[BMI088_ACC_CHIP_ID] = BMI088_ACC_CHIP_ID_VALUE;
    chip.acc_regs[BMI088_ACC_CONF] = 0xA8U;
    chip.acc_regs[BMI088_ACC_RANGE] = BMI088_ACC_RANGE_6G; /* 复位默认 ±6g */
    chip.acc_regs[BMI088_ACC_PWR_CONF] = BMI088_ACC_PWR_SUSPEND;
    chip.acc_regs[BMI088_ACC_PWR_CTRL] = BMI088_ACC_PWR_CTRL_OFF;
    chip.acc_spi_mode = false;
    chip.acc_enabled = false;
    chip.acc_active = false;
}

static void silicon_reset_gyro_regs(void)
{
    memset(chip.gyro_regs, 0, sizeof(chip.gyro_regs));
    chip.gyro_regs[BMI088_GYRO_CHIP_ID] = BMI088_GYRO_CHIP_ID_VALUE;
    chip.gyro_regs[BMI088_GYRO_RANGE] = BMI088_GYRO_RANGE_2000;
    chip.gyro_regs[BMI088_GYRO_BANDWIDTH] = BMI088_GYRO_BW_MUST_SET;
    chip.gyro_regs[BMI088_GYRO_LPM1] = BMI088_GYRO_LPM1_NORMAL;
    chip.gyro_lpm1 = BMI088_GYRO_LPM1_NORMAL;
}

static void silicon_power_on(void)
{
    memset(&chip, 0, sizeof(chip));
    silicon_reset_acc_regs();
    silicon_reset_gyro_regs();
    chip.gyro_rate_ok = true;
    chip.acc_raw[0] = 0;
    chip.acc_raw[1] = 0;
    chip.acc_raw[2] = 5461; /* ±6g 下约 +1.000g (5461/32768*6000 ≈ 1000 mg) */
    chip.temp_msb = 0x00U;
    chip.temp_lsb = 0x00U;
}

void bmi088_delay_us(uint32_t us)
{
    chip.time_us += us;
}

static void encode_i16_le(uint8_t *dst, int16_t v)
{
    const uint16_t u = (uint16_t)v;
    dst[0] = (uint8_t)(u & 0xFFU);
    dst[1] = (uint8_t)(u >> 8U);
}

static void update_acc_data_regs(void)
{
    int16_t out[3] = {chip.acc_raw[0], chip.acc_raw[1], chip.acc_raw[2]};
    const uint8_t st = chip.acc_regs[BMI088_ACC_SELF_TEST];

    if (st == BMI088_ACC_SELF_TEST_POS)
    {
        /* ±24g 下 1 mg ≈ 1.3653 LSB；正向激励 +1200/+1100/+700 mg */
        out[0] = (int16_t)(1638);
        out[1] = (int16_t)(1502);
        out[2] = chip.weak_acc_st_z ? (int16_t)(300) : (int16_t)(956);
    }
    else if (st == BMI088_ACC_SELF_TEST_NEG)
    {
        out[0] = (int16_t)(-1638);
        out[1] = (int16_t)(-1502);
        out[2] = chip.weak_acc_st_z ? (int16_t)(-200) : (int16_t)(-956);
    }

    encode_i16_le(&chip.acc_regs[BMI088_ACC_XOUT_L], out[0]);
    encode_i16_le(&chip.acc_regs[BMI088_ACC_YOUT_L], out[1]);
    encode_i16_le(&chip.acc_regs[BMI088_ACC_ZOUT_L], out[2]);
    chip.acc_regs[BMI088_ACC_SENSORTIME_0] = (uint8_t)(chip.sensortime_ticks & 0xFFU);
    chip.acc_regs[BMI088_ACC_SENSORTIME_1] = (uint8_t)((chip.sensortime_ticks >> 8U) & 0xFFU);
    chip.acc_regs[BMI088_ACC_SENSORTIME_2] = (uint8_t)((chip.sensortime_ticks >> 16U) & 0xFFU);
    chip.acc_regs[BMI088_ACC_TEMP_MSB] = chip.temp_msb;
    chip.acc_regs[BMI088_ACC_TEMP_LSB] = chip.temp_lsb;
    chip.acc_regs[BMI088_ACC_STATUS] = chip.acc_drdy ? BMI088_ACC_DRDY_MASK : 0x00U;
}

bool bmi088_bus_accel_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    assert(len >= 2U);
    assert(chip.time_us >= chip.por_time_us + BMI088_GYRO_POWER_MODE_US);
    assert(chip.time_us >= chip.bus_quiet_until_us); /* 陀螺仪 30 ms 静默窗口内不得触碰共享 SPI */

    if (chip.fail_next_bus)
    {
        chip.fail_next_bus = false;
        return false;
    }

    const bool is_read = (tx[0] & BMI088_SPI_READ_BIT) != 0U;
    const uint8_t reg = (uint8_t)(tx[0] & 0x7FU);

    /* 未建立 SPI 帧模式前，首次事务仅产生 CSB1 上升沿并返回无效数据。 */
    if (!chip.acc_spi_mode)
    {
        memset(rx, 0xFF, len);
        chip.acc_spi_mode = true;
        return true;
    }

    if (is_read)
    {
        assert(len >= BMI088_ACC_READ_OFFSET + 1U);
        update_acc_data_regs();
        rx[0] = 0xAAU;
        rx[1] = 0x5AU; /* 哑字节，驱动必须跳过 */
        for (uint16_t i = 0U; i < (uint16_t)(len - BMI088_ACC_READ_OFFSET); ++i)
        {
            const uint8_t addr = (uint8_t)((reg + i) & 0x7FU);
            uint8_t val = chip.acc_regs[addr];
            /* 在保留位注入非零噪声，验证驱动按 §5.1 掩码回读。 */
            if (addr == BMI088_ACC_RANGE) val |= 0xFCU;
            if (addr == BMI088_ACC_INT1_IO_CTRL) val |= 0xE1U;
            if (addr == BMI088_ACC_INT_MAP_DATA) val |= 0x88U;
            if (addr == BMI088_ACC_CONF && chip.corrupt_verify_acc_conf) val ^= 0x01U;
            if (addr == BMI088_ACC_ERR_REG && chip.force_acc_fatal_err) val |= 0x01U;
            rx[BMI088_ACC_READ_OFFSET + i] = val;
        }
        if (reg == BMI088_ACC_XOUT_L && (len - BMI088_ACC_READ_OFFSET) >= 6U)
        {
            chip.acc_burst_reads++;
            chip.acc_drdy = false; /* 读取加速度数据自动清除 DRDY 标志 */
        }
        return true;
    }

    /* 写事务：校验 §6.1 t_IDLE_wacc 写同步间隔，不满足则模拟真实硅片静默丢写。 */
    const uint32_t req_sync = (chip.acc_enabled && chip.acc_active)
                                  ? BMI088_WRITE_SYNC_NORMAL_US
                                  : BMI088_WRITE_SYNC_SUSPEND_US;
    if (chip.acc_last_write_us != 0U && (chip.time_us - chip.acc_last_write_us) < req_sync)
    {
        chip.acc_write_dropped = true;
        memset(rx, 0, len);
        return true;
    }
    chip.acc_last_write_us = chip.time_us;

    const uint8_t val = tx[1];
    if (reg == BMI088_ACC_SOFTRESET && val == BMI088_SOFT_RESET_CMD)
    {
        chip.acc_soft_resets++;
        silicon_reset_acc_regs();
    }
    else if (reg == BMI088_ACC_PWR_CTRL)
    {
        chip.acc_regs[reg] = val;
        chip.acc_enabled = (val == BMI088_ACC_PWR_CTRL_ON);
        if (!chip.acc_enabled)
        {
            assert(!chip.acc_active); /* 禁止在 active=true 时直接关 ACC_PWR_CTRL 造成状态孤立 */
        }
    }
    else if (reg == BMI088_ACC_PWR_CONF)
    {
        assert(chip.acc_enabled || val == BMI088_ACC_PWR_SUSPEND); /* 禁止未上电就写 ACTIVE */
        chip.acc_regs[reg] = val;
        chip.acc_active = (val == BMI088_ACC_PWR_ACTIVE);
    }
    else
    {
        chip.acc_regs[reg] = val;
        if (reg == BMI088_ACC_CONF && val == BMI088_ACC_ST_CONF_VALUE) chip.saw_acc_st_conf_ac = true;
        if (reg == BMI088_ACC_SELF_TEST && val == BMI088_ACC_SELF_TEST_POS) chip.saw_acc_st_pos = true;
        if (reg == BMI088_ACC_SELF_TEST && val == BMI088_ACC_SELF_TEST_NEG) chip.saw_acc_st_neg = true;
    }
    memset(rx, 0, len);
    return true;
}

bool bmi088_bus_gyro_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    assert(len >= 2U);
    assert(chip.time_us >= chip.por_time_us + BMI088_GYRO_POWER_MODE_US);
    assert(chip.time_us >= chip.bus_quiet_until_us);

    if (chip.fail_next_bus)
    {
        chip.fail_next_bus = false;
        return false;
    }

    const bool is_read = (tx[0] & BMI088_SPI_READ_BIT) != 0U;
    const uint8_t reg = (uint8_t)(tx[0] & 0x7FU);

    if (is_read)
    {
        encode_i16_le(&chip.gyro_regs[BMI088_GYRO_XOUT_L], chip.gyro_raw[0]);
        encode_i16_le(&chip.gyro_regs[BMI088_GYRO_YOUT_L], chip.gyro_raw[1]);
        encode_i16_le(&chip.gyro_regs[BMI088_GYRO_ZOUT_L], chip.gyro_raw[2]);

        uint8_t st = chip.gyro_rate_ok ? BMI088_GYRO_ST_RATE_OK_MASK : 0x00U;
        if (!chip.gyro_bist_force_timeout)
        {
            if (chip.gyro_bist_polls_left > 0U)
            {
                chip.gyro_bist_polls_left--;
            }
            else
            {
                st |= BMI088_GYRO_ST_BIST_RDY_MASK;
                if (chip.gyro_bist_force_fail) st |= BMI088_GYRO_ST_BIST_FAIL_MASK;
            }
        }
        chip.gyro_regs[BMI088_GYRO_SELF_TEST] = st;

        rx[0] = 0xAAU;
        for (uint16_t i = 0U; i < (uint16_t)(len - BMI088_GYRO_READ_OFFSET); ++i)
        {
            const uint8_t addr = (uint8_t)((reg + i) & 0x7FU);
            uint8_t val = chip.gyro_regs[addr];
            if (addr == BMI088_GYRO_BANDWIDTH) val = (uint8_t)((val & 0x07U) | 0xF8U); /* bit7=1 + 保留位噪声 */
            if (addr == BMI088_GYRO_CTRL) val |= 0x3FU;
            if (addr == BMI088_GYRO_INT3_INT4_IO_CONF) val |= 0xF0U;
            if (addr == BMI088_GYRO_INT3_INT4_IO_MAP) val |= 0x5AU;
            if (addr == BMI088_GYRO_CHIP_ID && chip.corrupt_gyro_id_once)
            {
                val = 0x00U;
                chip.corrupt_gyro_id_once = false;
            }
            rx[BMI088_GYRO_READ_OFFSET + i] = val;
        }
        if (reg == BMI088_GYRO_CHIP_ID && (len - BMI088_GYRO_READ_OFFSET) >= 8U)
        {
            chip.gyro_burst_reads++;
        }
        return true;
    }

    const uint32_t req_sync = (chip.gyro_lpm1 == BMI088_GYRO_LPM1_NORMAL)
                                  ? BMI088_WRITE_SYNC_NORMAL_US
                                  : BMI088_WRITE_SYNC_SUSPEND_US;
    if (chip.gyro_last_write_us != 0U && (chip.time_us - chip.gyro_last_write_us) < req_sync)
    {
        chip.gyro_write_dropped = true;
        memset(rx, 0, len);
        return true;
    }
    chip.gyro_last_write_us = chip.time_us;

    const uint8_t val = tx[1];
    if (reg == BMI088_GYRO_SOFTRESET && val == BMI088_SOFT_RESET_CMD)
    {
        chip.gyro_soft_resets++;
        silicon_reset_gyro_regs();
        if (chip.gyro_drop_rate_ok_on_second_reset && chip.gyro_soft_resets >= 2U)
        {
            chip.gyro_rate_ok = false;
        }
        chip.bus_quiet_until_us = chip.time_us + BMI088_GYRO_SOFTRESET_US;
    }
    else if (reg == BMI088_GYRO_LPM1)
    {
        /* §5.5.7 禁止 Suspend <-> DeepSuspend 直切 */
        assert(!(chip.gyro_lpm1 == BMI088_GYRO_LPM1_SUSPEND && val == BMI088_GYRO_LPM1_DEEP_SUSPEND));
        assert(!(chip.gyro_lpm1 == BMI088_GYRO_LPM1_DEEP_SUSPEND && val == BMI088_GYRO_LPM1_SUSPEND));
        if (chip.gyro_lpm1 == BMI088_GYRO_LPM1_DEEP_SUSPEND && val == BMI088_GYRO_LPM1_NORMAL)
        {
            /* §4.1.2 退出 DeepSuspend 丢失配置寄存器 */
            silicon_reset_gyro_regs();
        }
        chip.gyro_lpm1 = val;
        chip.gyro_regs[reg] = val;
        chip.bus_quiet_until_us = chip.time_us + BMI088_GYRO_POWER_MODE_US;
    }
    else if (reg == BMI088_GYRO_SELF_TEST && val == BMI088_GYRO_BIST_TRIG_CMD)
    {
        chip.gyro_bist_polls_left = 4U;
    }
    else
    {
        chip.gyro_regs[reg] = val;
    }
    memset(rx, 0, len);
    return true;
}

int main(void)
{
    bmi088_sample_t s;
    float temp = -99.0f;
    uint32_t t_us = 0U;
    bool flag = false;

    /* 1. 未初始化前拒绝所有运行期读取 */
    assert(!bmi088_is_live());
    assert(bmi088_read_gyro(&s) == BMI088_ERR_NOT_READY);
    assert(bmi088_read_accel(&s) == BMI088_ERR_NOT_READY);

    /* 2. 完整冷启动 + 加速度计 13 步自检 + 陀螺仪 BIST + 保留位噪声掩码回读 */
    silicon_power_on();
    assert(bmi088_init(true) == BMI088_OK);
    assert(bmi088_is_live());
    assert(!chip.acc_write_dropped && !chip.gyro_write_dropped);
    assert(chip.saw_acc_st_conf_ac && chip.saw_acc_st_pos && chip.saw_acc_st_neg);
    assert(chip.acc_soft_resets == 2U); /* 启动复位 + 自检后强制复位 */
    assert(chip.gyro_soft_resets == 2U);
    assert(chip.acc_regs[BMI088_ACC_CONF] == 0x8AU); /* OSR4 + 400 Hz */
    assert(chip.acc_regs[BMI088_ACC_RANGE] == BMI088_ACC_RANGE_24G);
    assert(chip.acc_regs[BMI088_ACC_INT1_IO_CTRL] == 0x08U); /* 推挽低有效，匹配 gpio.c FALLING */
    assert(chip.gyro_regs[BMI088_GYRO_INT3_INT4_IO_CONF] == 0x00U); /* 推挽低有效 */

    /* 3. 物理换算、饱和检测、温度有效性、SENSORTIME 与 rate_ok */
    chip.gyro_raw[0] = 16384; /* +1000 dps */
    chip.gyro_raw[1] = -32768; /* 负满量程饱和 */
    chip.gyro_raw[2] = 0;
    assert(bmi088_read_gyro(&s) == BMI088_OK);
    assert(s.saturated);
    assert(fabsf(s.data[0] - (1000.0f * BMI088_DEG_TO_RAD)) < 1e-4f);

    /* 4. 运行期 GYRO_CHIP_ID 异常拦截且不覆写旧数据 */
    chip.gyro_raw[0] = 0; chip.gyro_raw[1] = 0; chip.gyro_raw[2] = 0;
    assert(bmi088_read_gyro(&s) == BMI088_OK && !s.saturated);
    s.data[0] = 1.234f;
    chip.corrupt_gyro_id_once = true;
    assert(bmi088_read_gyro(&s) == BMI088_ERR_GYRO_CHIP_ID);
    assert(s.data[0] == 1.234f); /* 失败不得覆写输出 */

    /* 5. DRDY 顺序与加速度读数 */
    chip.acc_drdy = true;
    chip.acc_raw[0] = 0; chip.acc_raw[1] = 0; chip.acc_raw[2] = 1365; /* ±24g 下约 1g */
    assert(bmi088_accel_drdy(&flag) == BMI088_OK && flag);
    assert(bmi088_read_accel(&s) == BMI088_OK && !s.saturated);
    assert(fabsf(s.data[2] - (1365.0f * 24.0f * 9.80665f / 32768.0f)) < 1e-4f);
    assert(bmi088_accel_drdy(&flag) == BMI088_OK && !flag); /* 读后自动清 DRDY */

    /* 6. 温度正常、负偏移与 0x80 无效值拒绝 */
    chip.temp_msb = 0x00U; chip.temp_lsb = 0x00U;
    assert(bmi088_read_temp(&temp) == BMI088_OK && fabsf(temp - 23.0f) < 1e-5f);
    chip.temp_msb = 0xFFU; chip.temp_lsb = 0xE0U; /* -1 LSB = 22.875 C */
    assert(bmi088_read_temp(&temp) == BMI088_OK && fabsf(temp - 22.875f) < 1e-5f);
    chip.temp_msb = 0x80U; chip.temp_lsb = 0x00U; /* 无效温度 */
    assert(bmi088_read_temp(&temp) == BMI088_ERR_INVALID_TEMP);
    assert(fabsf(temp - 22.875f) < 1e-5f); /* 不覆写旧有效温度 */

    /* 7. SENSORTIME 精确有理数换算与 rate_ok */
    chip.sensortime_ticks = 1600U; /* 1600 * 625 / 16 = 62500 us */
    assert(bmi088_read_time(&t_us) == BMI088_OK && t_us == 62500U);
    chip.gyro_rate_ok = false;
    assert(bmi088_gyro_rate_ok(&flag) == BMI088_OK && !flag);
    chip.gyro_rate_ok = true;
    assert(bmi088_gyro_rate_ok(&flag) == BMI088_OK && flag);

    /* 8. 电源模式合法步进：Gyro Suspend <-> DeepSuspend 必须经 Normal 且 DeepSuspend 标记配置过期 */
    assert(bmi088_set_gyro_power(BMI088_GYRO_PWR_SUSPEND) == BMI088_OK);
    assert(!bmi088_is_live());
    assert(bmi088_set_gyro_power(BMI088_GYRO_PWR_DEEP_SUSPEND) == BMI088_OK);
    assert(bmi088_set_gyro_power(BMI088_GYRO_PWR_SUSPEND) == BMI088_OK);
    assert(bmi088_set_gyro_power(BMI088_GYRO_PWR_NORMAL) == BMI088_OK);
    assert(!bmi088_is_live()); /* 退出 DeepSuspend 后必须重配 */

    /* 9. 故障注入：回读校验失败、Gyro BIST 失败/超时、静止前提失败、Acc 自检 Z 轴不达标、ACC_ERR_REG */
    silicon_power_on();
    chip.corrupt_verify_acc_conf = true;
    assert(bmi088_init(false) == BMI088_ERR_VERIFY && !bmi088_is_live());

    silicon_power_on();
    chip.gyro_bist_force_fail = true;
    assert(bmi088_init(false) == BMI088_ERR_GYRO_BIST_FAIL);

    silicon_power_on();
    chip.gyro_rate_ok = false;
    assert(bmi088_init(false) == BMI088_ERR_GYRO_BIST_FAIL && !bmi088_is_live());

    silicon_power_on();
    chip.gyro_drop_rate_ok_on_second_reset = true;
    assert(bmi088_init(true) == BMI088_ERR_GYRO_BIST_FAIL && !bmi088_is_live());

    silicon_power_on();
    chip.gyro_bist_force_timeout = true;
    assert(bmi088_init(false) == BMI088_ERR_GYRO_BIST_TIMEOUT);

    silicon_power_on();
    chip.acc_raw[2] = 12000; /* ±6g 下约 2.2g，超出 1g±300mg 静止前提 */
    assert(bmi088_init(true) == BMI088_ERR_ACC_NOT_AT_REST);

    silicon_power_on();
    chip.weak_acc_st_z = true; /* Z 轴差值仅 366 mg < 500 mg */
    assert(bmi088_init(true) == BMI088_ERR_ACC_ST_FAIL);

    silicon_power_on();
    chip.force_acc_fatal_err = true;
    assert(bmi088_init(false) == BMI088_ERR_ACC_FAULT && !bmi088_is_live());

    puts("BMI088 硅片状态机仿真: POR/写同步/30ms静默/电源阶梯/掩码回读/BIST/13步自检/饱和/无效温度/故障注入全部通过");
    return 0;
}
'''


# ---------------------------------------------------------------------------
# 刚体四元数物理工具（float64 地面真值）
# ---------------------------------------------------------------------------
def quat_mul(q1, q2):
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def quat_conj(q):
    return (q[0], -q[1], -q[2], -q[3])


def quat_norm(q):
    n = math.sqrt(sum(c * c for c in q))
    return tuple(c / n for c in q)


def quat_rotate(q, v):
    qv = (0.0, v[0], v[1], v[2])
    r = quat_mul(quat_mul(q, qv), quat_conj(q))
    return (r[1], r[2], r[3])


def quat_from_euler(roll, pitch, yaw):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        cy * cp * cr + sy * sp * sr,
        cy * cp * sr - sy * sp * cr,
        cy * sp * cr + sy * cp * sr,
        sy * cp * cr - cy * sp * sr,
    )


def quat_to_euler_deg(q):
    w, x, y, z = q
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


def quat_angle_err_deg(q_est, q_true):
    dot = abs(sum(a * b for a, b in zip(q_est, q_true)))
    dot = min(1.0, max(-1.0, dot))
    return math.degrees(2.0 * math.acos(dot))


def wrap_deg(angle_deg):
    return (angle_deg + 180.0) % 360.0 - 180.0


def integrate_true_quat(q, omega_body, dt):
    wn = math.sqrt(sum(w * w for w in omega_body))
    if wn < 1e-12:
        return q
    half = 0.5 * wn * dt
    s = math.sin(half) / wn
    dq = (math.cos(half), omega_body[0] * s, omega_body[1] * s, omega_body[2] * s)
    return quat_norm(quat_mul(q, dq))


def quantize_bmi088_gyro(omega):
    scale = (2000.0 * math.pi / 180.0) / 32768.0
    return [max(-32767, min(32767, int(round(w / scale)))) * scale for w in omega]


def quantize_bmi088_accel(acc):
    scale = (24.0 * 9.80665) / 32768.0
    return [max(-32767, min(32767, int(round(a / scale)))) * scale for a in acc]


def compile_cmsis_objs(tmpdir: Path, pic: bool) -> list[str]:
    objs: list[str] = []
    prefix = "pic" if pic else "bin"
    for src in CMSIS_SOURCES:
        obj = tmpdir / f"{prefix}_{Path(src).stem}.o"
        cmd = [
            "gcc", "-std=c11", "-O2", "-c",
            *(["-fPIC"] if pic else ["-fno-pie"]),
            "-D__GNUC_PYTHON__",
            "-I", str(CMSIS_DSP / "Include"),
            "-I", str(CMSIS_DSP / "PrivateInclude"),
            str(CMSIS_DSP / src),
            "-o", str(obj),
        ]
        subprocess.run(cmd, check=True)
        objs.append(str(obj))
    return objs


def build_vqf_lib(tmpdir: Path, name: str, cmsis_objs: list[str], extra_defs: list[str]):
    so_path = tmpdir / f"{name}.so"
    vqf_obj = tmpdir / f"{name}_vqf.o"
    subprocess.run([
        "gcc", "-std=c11", "-O2", "-c", "-fPIC",
        "-Wall", "-Wextra", "-Werror", "-Wmissing-prototypes",
        "-D__GNUC_PYTHON__",
        *extra_defs,
        "-I", str(ROOT / "user/algorithm/vqf"),
        "-I", str(CMSIS_DSP / "Include"),
        "-I", str(CMSIS_DSP / "PrivateInclude"),
        str(ROOT / "user/algorithm/vqf/vqf.c"),
        "-o", str(vqf_obj),
    ], check=True)
    subprocess.run([
        "gcc", "-shared", str(vqf_obj), *cmsis_objs, "-lm", "-o", str(so_path),
    ], check=True)
    lib = ctypes.CDLL(str(so_path))
    f3 = ctypes.c_float * 3
    f4 = ctypes.c_float * 4
    lib.initVqf.argtypes = [ctypes.c_float, ctypes.c_float, ctypes.c_float]
    lib.updateGyr.argtypes = [ctypes.POINTER(ctypes.c_float)]
    lib.updateGyrDt.argtypes = [ctypes.POINTER(ctypes.c_float), ctypes.c_float]
    lib.updateAcc.argtypes = [ctypes.POINTER(ctypes.c_float)]
    lib.updateMag.argtypes = [ctypes.POINTER(ctypes.c_float)]
    lib.getQuat3D.argtypes = [ctypes.POINTER(ctypes.c_float)]
    lib.getQuat6D.argtypes = [ctypes.POINTER(ctypes.c_float)]
    lib.getQuat9D.argtypes = [ctypes.POINTER(ctypes.c_float)]
    lib.getBiasEstimate.argtypes = [ctypes.POINTER(ctypes.c_float)]
    lib.getBiasEstimate.restype = ctypes.c_float
    lib.setBiasEstimate.argtypes = [ctypes.POINTER(ctypes.c_float), ctypes.c_float]
    lib.setTauAcc.argtypes = [ctypes.c_float]
    lib.getRestDetected.restype = ctypes.c_bool
    return lib, f3, f4


def run_vqf_physics_suite(tmpdir: Path, cmsis_pic_objs: list[str]) -> None:
    lib_mixed, f3, f4 = build_vqf_lib(tmpdir, "vqf_mixed", cmsis_pic_objs, [])
    lib_single, _, _ = build_vqf_lib(tmpdir, "vqf_single", cmsis_pic_objs, ["-DVQF_TEST_F32_FILTER"])

    # ---- 场景 1：混合精度 vs 单精度二阶 Butterworth IIR (b0 ≈ 3.47e-7) 精度对比 ----
    # 连续静止 15 s 后阶跃横滚 25° 维持 25 s，验证双精度 DF2T IIR 无截断偏差。
    def eval_tilt_step(lib):
        lib.initVqf(0.001, 0.0025, 0.0)
        q_target = quat_from_euler(math.radians(25.0), math.radians(-10.0), 0.0)
        g_body_flat = (0.0, 0.0, 9.80665)
        g_body_tilt = quat_rotate(quat_conj(q_target), (0.0, 0.0, 9.80665))
        zero_gyr = f3(0.0, 0.0, 0.0)
        for step in range(40000):  # 40 s @ 1 kHz
            lib.updateGyr(zero_gyr)
            if (step * 400) // 1000 != ((step - 1) * 400) // 1000 or step == 0:
                g = g_body_flat if step < 15000 else g_body_tilt
                lib.updateAcc(f3(*g))
        q_out = f4()
        lib.getQuat6D(q_out)
        r, p, _ = quat_to_euler_deg(tuple(q_out))
        return abs(r - 25.0), abs(p - (-10.0))

    r_err_m, p_err_m = eval_tilt_step(lib_mixed)
    r_err_s, p_err_s = eval_tilt_step(lib_single)
    assert r_err_m < 0.05 and p_err_m < 0.05, f"混合精度 IIR 倾角误差过大: roll={r_err_m:.4f}, pitch={p_err_m:.4f}"
    print(f"场景1 IIR混合精度验证: MIXED(roll={r_err_m:.4f}°, pitch={p_err_m:.4f}°) vs SINGLE(roll={r_err_s:.4f}°, pitch={p_err_s:.4f}°) 通过")

    # ---- 场景 2：静止检测与在线陀螺零偏收敛（30 s，含白噪声与 16-bit 量化）----
    rng = random.Random(20261215)
    lib_mixed.initVqf(0.001, 0.0025, 0.0)
    q_static = quat_from_euler(math.radians(12.0), math.radians(-8.0), 0.0)
    true_bias = (0.008, -0.006, 0.010)
    g_static = quat_rotate(quat_conj(q_static), (0.0, 0.0, 9.80665))
    rest_triggered_t = None
    for step in range(30000):
        gyr = quantize_bmi088_gyro([true_bias[i] + rng.gauss(0.0, 0.0015) for i in range(3)])
        lib_mixed.updateGyr(f3(*gyr))
        if (step * 400) // 1000 != ((step - 1) * 400) // 1000 or step == 0:
            acc = quantize_bmi088_accel([g_static[i] + rng.gauss(0.0, 0.025) for i in range(3)])
            lib_mixed.updateAcc(f3(*acc))
        if rest_triggered_t is None and lib_mixed.getRestDetected():
            rest_triggered_t = step * 0.001

    est_bias = f3()
    sigma = lib_mixed.getBiasEstimate(est_bias)
    q_out = f4()
    lib_mixed.getQuat6D(q_out)
    r, p, _ = quat_to_euler_deg(tuple(q_out))
    bias_err = [abs(est_bias[i] - true_bias[i]) for i in range(3)]
    assert rest_triggered_t is not None and rest_triggered_t < 3.0, f"静止检测超时: {rest_triggered_t}"
    assert max(bias_err) < 0.0015, f"在线零偏收敛误差超限: {bias_err}"
    assert abs(r - 12.0) < 0.15 and abs(p - (-8.0)) < 0.15, f"静止倾角误差超限: roll={r}, pitch={p}"
    print(f"场景2 静止在线零偏收敛: rest@{rest_triggered_t:.2f}s, max_bias_err={max(bias_err):.5f} rad/s, sigma={sigma:.5f}, tilt_err=({abs(r-12):.3f}°,{abs(p+8):.3f}°) 通过")

    # ---- 场景 3：哨兵高速小陀螺 12 rad/s 持续 40 s（76 圈）+ 坡面 + 离心力 + 振动 ----
    rng = random.Random(20261216)
    lib_mixed.initVqf(0.001, 0.0025, 0.0)
    init_bias = f3(0.002, -0.003, 0.001)
    lib_mixed.setBiasEstimate(init_bias, 0.0175)
    q_true = quat_from_euler(math.radians(-3.0), math.radians(5.0), 0.0)
    # 预先让 VQF 对齐初始静态坡度 2 s
    g_init = quat_rotate(quat_conj(q_true), (0.0, 0.0, 9.80665))
    for step in range(2000):
        lib_mixed.updateGyr(f3(*init_bias))
        if (step * 400) // 1000 != ((step - 1) * 400) // 1000 or step == 0:
            lib_mixed.updateAcc(f3(*g_init))

    q_est0 = f4()
    lib_mixed.getQuat6D(q_est0)
    yaw0_offset = wrap_deg(quat_to_euler_deg(tuple(q_est0))[2] - quat_to_euler_deg(q_true)[2])

    rp_sq_err = 0.0
    rp_max_err = 0.0
    max_norm_err = 0.0
    spin_steps = 40000  # 40 s @ 12 rad/s = 480 rad ≈ 76.4 圈
    for step in range(spin_steps):
        t = step * 0.001
        # 绕地理 Z 轴 12 rad/s 旋转，投影到机体系
        omega_world = (0.0, 0.0, 12.0)
        omega_body = quat_rotate(quat_conj(q_true), omega_world)
        q_true = integrate_true_quat(q_true, omega_body, 0.001)

        gyr = quantize_bmi088_gyro([omega_body[i] + init_bias[i] + rng.gauss(0.0, 0.0015) for i in range(3)])
        lib_mixed.updateGyr(f3(*gyr))

        if (step * 400) // 1000 != ((step - 1) * 400) // 1000 or step == 0:
            g_body = quat_rotate(quat_conj(q_true), (0.0, 0.0, 9.80665))
            # 偏心安装离心加速度 0.8 m/s² + 底盘高频振动噪声
            acc_body = [
                g_body[0] + 0.8 * math.cos(12.0 * t) + rng.gauss(0.0, 0.35),
                g_body[1] + 0.8 * math.sin(12.0 * t) + rng.gauss(0.0, 0.35),
                g_body[2] + rng.gauss(0.0, 0.35),
            ]
            lib_mixed.updateAcc(f3(*quantize_bmi088_accel(acc_body)))

        q_est = f4()
        lib_mixed.getQuat6D(q_est)
        qn = math.sqrt(sum(c * c for c in q_est))
        max_norm_err = max(max_norm_err, abs(qn - 1.0))
        er, ep, _ = quat_to_euler_deg(tuple(q_est))
        tr, tp, _ = quat_to_euler_deg(q_true)
        rp_err = math.hypot(wrap_deg(er - tr), wrap_deg(ep - tp))
        rp_sq_err += rp_err * rp_err
        rp_max_err = max(rp_max_err, rp_err)

    q_est_final = f4()
    lib_mixed.getQuat6D(q_est_final)
    yaw_err = abs(wrap_deg(quat_to_euler_deg(tuple(q_est_final))[2] - quat_to_euler_deg(q_true)[2] - yaw0_offset))
    rp_rms = math.sqrt(rp_sq_err / spin_steps)
    assert yaw_err < 1.5, f"40s 小陀螺航向误差超限: {yaw_err:.3f}°"
    assert rp_rms < 0.5 and rp_max_err < 1.5, f"小陀螺倾角误差超限: rms={rp_rms:.3f}°, max={rp_max_err:.3f}°"
    assert max_norm_err < 1e-5, f"四元数模长漂移超限: {max_norm_err}"
    print(f"场景3 12rad/s 40s(76圈)小陀螺: yaw_err={yaw_err:.3f}°, tilt_rms={rp_rms:.3f}°, tilt_max={rp_max_err:.3f}°, |norm-1|={max_norm_err:.1e} 通过")

    # ---- 场景 4：三轴大幅度耦合机动（20 s，±40° 滚转/俯仰 + 全向航向）----
    lib_mixed.initVqf(0.001, 0.0025, 0.0)
    q_true = (1.0, 0.0, 0.0, 0.0)
    geo_sq = 0.0
    geo_max = 0.0
    steps_3d = 20000
    for step in range(steps_3d):
        t = step * 0.001
        omega = (
            1.2 * math.sin(1.7 * t),
            1.0 * math.cos(1.3 * t),
            2.5 * math.sin(0.6 * t),
        )
        q_true = integrate_true_quat(q_true, omega, 0.001)
        lib_mixed.updateGyr(f3(*quantize_bmi088_gyro(omega)))
        if (step * 400) // 1000 != ((step - 1) * 400) // 1000 or step == 0:
            g_body = quat_rotate(quat_conj(q_true), (0.0, 0.0, 9.80665))
            lib_mixed.updateAcc(f3(*quantize_bmi088_accel(g_body)))
        q_est = f4()
        lib_mixed.getQuat6D(q_est)
        err = quat_angle_err_deg(tuple(q_est), q_true)
        geo_sq += err * err
        geo_max = max(geo_max, err)
    geo_rms = math.sqrt(geo_sq / steps_3d)
    assert geo_rms < 0.4 and geo_max < 1.0, f"三轴机动姿态误差超限: rms={geo_rms:.3f}°, max={geo_max:.3f}°"
    print(f"场景4 三轴耦合机动(20s): geodesic_rms={geo_rms:.3f}°, max={geo_max:.3f}° 通过")

    # ---- 场景 5：任务调度抖动与系统性超期 —— DWT 实测 dt (updateGyrDt) vs 固定 dt (updateGyr) ----
    rng = random.Random(20261217)
    dts = [max(0.0007, min(0.0018, rng.gauss(0.00112, 0.00018))) for _ in range(9000)]

    def run_jitter(use_real_dt: bool) -> float:
        lib_mixed.initVqf(0.001, 0.0025, 0.0)
        q_t = (1.0, 0.0, 0.0, 0.0)
        t_acc = 0.0
        next_acc_t = 0.0
        omega = (0.0, 0.0, 8.0)
        for dt in dts:
            q_t = integrate_true_quat(q_t, omega, dt)
            t_acc += dt
            if use_real_dt:
                lib_mixed.updateGyrDt(f3(*omega), ctypes.c_float(dt))
            else:
                lib_mixed.updateGyr(f3(*omega))
            if t_acc >= next_acc_t:
                lib_mixed.updateAcc(f3(0.0, 0.0, 9.80665))
                next_acc_t += 0.0025
        q_e = f4()
        lib_mixed.getQuat6D(q_e)
        return abs(wrap_deg(quat_to_euler_deg(tuple(q_e))[2] - quat_to_euler_deg(q_t)[2]))

    err_fixed = run_jitter(False)
    err_dwt = run_jitter(True)
    assert err_dwt < 0.5, f"DWT 实测 dt 航向误差过大: {err_dwt:.3f}°"
    assert err_fixed > 10.0, f"固定 dt 预期应暴露明显积分偏差: {err_fixed:.3f}°"
    print(f"场景5 调度抖动 DWT 实测 dt: updateGyrDt误差={err_dwt:.4f}° vs 固定dt误差={err_fixed:.2f}° 通过")

    # ---- 场景 5b：tau < Ts/2 直通稳定性 + 100 圈纯小角陀螺积分精度 + 9D 严格单位四元数 ----
    lib_mixed.initVqf(0.001, 0.0025, 0.01)
    lib_mixed.setTauAcc(0.001)  # < accTs / 2 = 0.00125 s，应自动切直通不失稳
    q_tilt = quat_from_euler(math.radians(15.0), 0.0, 0.0)
    g_tilt = quat_rotate(quat_conj(q_tilt), (0.0, 0.0, 9.80665))
    for _ in range(200):
        lib_mixed.updateGyr(f3(0.0, 0.0, 0.0))
        lib_mixed.updateAcc(f3(*g_tilt))
        lib_mixed.updateMag(f3(0.2, 0.4, -0.3))
    q_pt = f4()
    lib_mixed.getQuat6D(q_pt)
    assert all(math.isfinite(x) for x in q_pt), f"tau < Ts/2 直通产生非有限值: {tuple(q_pt)}"
    r_pt, p_pt, _ = quat_to_euler_deg(tuple(q_pt))
    assert abs(r_pt - 15.0) < 0.1 and abs(p_pt) < 0.1, f"tau < Ts/2 直通倾角异常: roll={r_pt:.3f}, pitch={p_pt:.3f}"
    q9 = f4()
    lib_mixed.getQuat9D(q9)
    q9_norm_err = abs(math.sqrt(sum(x * x for x in q9)) - 1.0)
    assert q9_norm_err < 1e-6, f"9D 四元数未保持单位模长: |norm-1|={q9_norm_err:.3e}"

    lib_mixed.setTauAcc(0.0)  # tau <= 0 也应安全直通不除零
    lib_mixed.updateAcc(f3(*g_tilt))
    lib_mixed.getQuat6D(q_pt)
    assert all(math.isfinite(x) for x in q_pt), "tau == 0 产生非有限值"

    # 10 rad/s 旋转 100 圈（62.832 s @ 1 kHz，half_angle = 0.005 rad），验证小角多项式无 512 点查表 -25 ppm 比例漂移
    lib_mixed.initVqf(0.001, 0.0025, 0.0)
    omega_z = 10.0
    steps_100rev = int(round(100.0 * 2.0 * math.pi / (omega_z * 0.001)))
    q_t3 = (1.0, 0.0, 0.0, 0.0)
    gyr_z = f3(0.0, 0.0, omega_z)
    for _ in range(steps_100rev):
        q_t3 = integrate_true_quat(q_t3, (0.0, 0.0, omega_z), 0.001)
        lib_mixed.updateGyr(gyr_z)
    q3 = f4()
    lib_mixed.getQuat3D(q3)
    err_100rev = abs(wrap_deg(quat_to_euler_deg(tuple(q3))[2] - quat_to_euler_deg(q_t3)[2]))
    assert err_100rev < 0.02, f"100 圈纯陀螺小角积分比例误差过大: {err_100rev:.5f}°"
    print(f"场景5b 直通保护与小角精度: tau<Ts/2 roll={r_pt:.3f}°, |q9D|-1={q9_norm_err:.2e}, 100圈误差={err_100rev:.5f}° 通过")


# ---------------------------------------------------------------------------
# 第三部分：bmi088_driver.c + VQF 闭环 DRDY 时序验证（证明先查 DRDY 再读 ACC 生效）
# ---------------------------------------------------------------------------
CLOSED_LOOP_C = r'''
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "bmi088_middleware.h"
#include "bmi088_driver.h"
#include "bmi088_reg.h"
#include "vqf.h"

static bool acc_spi_mode;
static bool acc_drdy;
static uint8_t acc_regs[128];
static uint8_t gyro_regs[128];
static int16_t acc_raw[3];
static int16_t gyro_raw[3];

void bmi088_delay_us(uint32_t us) { (void)us; }

static void put_i16(uint8_t *p, int16_t v)
{
    const uint16_t u = (uint16_t)v;
    p[0] = (uint8_t)(u & 0xFFU);
    p[1] = (uint8_t)(u >> 8U);
}

bool bmi088_bus_accel_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    const bool rd = (tx[0] & BMI088_SPI_READ_BIT) != 0U;
    const uint8_t reg = (uint8_t)(tx[0] & 0x7FU);
    if (!acc_spi_mode) { memset(rx, 0xFF, len); acc_spi_mode = true; return true; }
    if (rd)
    {
        put_i16(&acc_regs[BMI088_ACC_XOUT_L], acc_raw[0]);
        put_i16(&acc_regs[BMI088_ACC_YOUT_L], acc_raw[1]);
        put_i16(&acc_regs[BMI088_ACC_ZOUT_L], acc_raw[2]);
        acc_regs[BMI088_ACC_STATUS] = acc_drdy ? BMI088_ACC_DRDY_MASK : 0x00U;
        rx[0] = 0; rx[1] = 0;
        for (uint16_t i = 0; i < (uint16_t)(len - 2U); ++i) rx[2U + i] = acc_regs[(reg + i) & 0x7FU];
        if (reg == BMI088_ACC_XOUT_L) acc_drdy = false; /* 读寄存器自动清硬件 DRDY */
        return true;
    }
    if (reg == BMI088_ACC_SOFTRESET && tx[1] == BMI088_SOFT_RESET_CMD) acc_spi_mode = false;
    else acc_regs[reg] = tx[1];
    memset(rx, 0, len);
    return true;
}

bool bmi088_bus_gyro_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    const bool rd = (tx[0] & BMI088_SPI_READ_BIT) != 0U;
    const uint8_t reg = (uint8_t)(tx[0] & 0x7FU);
    if (rd)
    {
        put_i16(&gyro_regs[BMI088_GYRO_XOUT_L], gyro_raw[0]);
        put_i16(&gyro_regs[BMI088_GYRO_YOUT_L], gyro_raw[1]);
        put_i16(&gyro_regs[BMI088_GYRO_ZOUT_L], gyro_raw[2]);
        gyro_regs[BMI088_GYRO_SELF_TEST] = BMI088_GYRO_ST_BIST_RDY_MASK | BMI088_GYRO_ST_RATE_OK_MASK;
        rx[0] = 0;
        for (uint16_t i = 0; i < (uint16_t)(len - 1U); ++i) rx[1U + i] = gyro_regs[(reg + i) & 0x7FU];
        return true;
    }
    gyro_regs[reg] = tx[1];
    memset(rx, 0, len);
    return true;
}

static float run_closed_loop(bool check_drdy_first, uint32_t *acc_updates_out)
{
    memset(acc_regs, 0, sizeof(acc_regs));
    memset(gyro_regs, 0, sizeof(gyro_regs));
    acc_regs[BMI088_ACC_CHIP_ID] = BMI088_ACC_CHIP_ID_VALUE;
    gyro_regs[BMI088_GYRO_CHIP_ID] = BMI088_GYRO_CHIP_ID_VALUE;
    acc_spi_mode = false;
    acc_drdy = false;
    assert(bmi088_init(false) == BMI088_OK);

    initVqf(0.001f, 0.0025f, 0.0f);
    /* 设定 20° 横滚静态重力：g_body = [0, g*sin(20°), g*cos(20°)]（±24g 量程） */
    const float roll_rad = 20.0f * 0.01745329252f;
    const float lsb_per_mps2 = 32768.0f / (24.0f * 9.80665f);
    acc_raw[0] = 0;
    acc_raw[1] = (int16_t)lroundf(9.80665f * sinf(roll_rad) * lsb_per_mps2);
    acc_raw[2] = (int16_t)lroundf(9.80665f * cosf(roll_rad) * lsb_per_mps2);
    gyro_raw[0] = 0; gyro_raw[1] = 0; gyro_raw[2] = 0;

    uint32_t acc_updates = 0U;
    for (uint32_t tick = 0U; tick < 15000U; ++tick)
    {
        bmi088_sample_t g;
        bmi088_sample_t a;
        bool ready = false;

        /* 400 Hz 硬件 DRDY 触发 */
        if (tick == 0U || ((tick * 400U) / 1000U != ((tick - 1U) * 400U) / 1000U))
        {
            acc_drdy = true;
        }

        assert(bmi088_read_gyro(&g) == BMI088_OK);
        updateGyrDt(g.data, 0.001f);

        if (check_drdy_first)
        {
            assert(bmi088_accel_drdy(&ready) == BMI088_OK);
            if (ready)
            {
                assert(bmi088_read_accel(&a) == BMI088_OK);
                updateAcc(a.data);
                acc_updates++;
            }
        }
        else
        {
            /* 旧版错误时序：先读加速度寄存器（清掉硬件 DRDY），再查状态 */
            assert(bmi088_read_accel(&a) == BMI088_OK);
            assert(bmi088_accel_drdy(&ready) == BMI088_OK);
            if (ready)
            {
                updateAcc(a.data);
                acc_updates++;
            }
        }
    }

    float q[4];
    getQuat6D(q);
    const float roll_deg = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]),
                                  1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2])) * 57.295779513f;
    *acc_updates_out = acc_updates;
    return roll_deg;
}

int main(void)
{
    uint32_t good_updates = 0U;
    uint32_t bad_updates = 0U;
    const float roll_good = run_closed_loop(true, &good_updates);
    const float roll_bad = run_closed_loop(false, &bad_updates);

    assert(good_updates == 6000U); /* 15 s * 400 Hz */
    assert(fabsf(roll_good - 20.0f) < 0.1f);
    assert(bad_updates == 0U && fabsf(roll_bad) < 1e-3f);
    printf("场景6 闭环DRDY时序: 正确顺序(%u次更新, roll=%.3f°) vs 旧错误顺序(%u次更新, roll=%.3f°) 通过\n",
           good_updates, roll_good, bad_updates, roll_bad);
    return 0;
}
'''


def main() -> None:
    with tempfile.TemporaryDirectory(prefix="sentry-imu-sim-") as tmp:
        tmpdir = Path(tmp)

        # 1. 编译运行 BMI088 硅片状态机仿真
        bmi_src = tmpdir / "bmi088_sim.c"
        bmi_bin = tmpdir / "bmi088_sim"
        bmi_src.write_text(BMI088_SIM_HARNESS)
        subprocess.run([
            "gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-fno-pie", "-no-pie",
            "-I", str(ROOT / "user/module/bmi088"),
            str(bmi_src),
            str(ROOT / "user/module/bmi088/bmi088_driver.c"),
            "-lm", "-o", str(bmi_bin),
        ], check=True)
        subprocess.run([str(bmi_bin)], check=True)

        # 2. 编译运行 VQF + CMSIS-DSP 物理仿真（场景 1~5）
        cmsis_pic_objs = compile_cmsis_objs(tmpdir, pic=True)
        run_vqf_physics_suite(tmpdir, cmsis_pic_objs)

        # 3. 编译运行 BMI088 + VQF 闭环 DRDY 时序验证（场景 6）
        cmsis_bin_objs = compile_cmsis_objs(tmpdir, pic=False)
        loop_src = tmpdir / "closed_loop.c"
        loop_bin = tmpdir / "closed_loop"
        loop_src.write_text(CLOSED_LOOP_C)
        subprocess.run([
            "gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-fno-pie", "-no-pie",
            "-D__GNUC_PYTHON__",
            "-I", str(ROOT / "user/module/bmi088"),
            "-I", str(ROOT / "user/algorithm/vqf"),
            "-I", str(CMSIS_DSP / "Include"),
            "-I", str(CMSIS_DSP / "PrivateInclude"),
            str(loop_src),
            str(ROOT / "user/module/bmi088/bmi088_driver.c"),
            str(ROOT / "user/algorithm/vqf/vqf.c"),
            *cmsis_bin_objs,
            "-lm", "-o", str(loop_bin),
        ], check=True)
        subprocess.run([str(loop_bin)], check=True)

        # 4. 编译运行真实 ins_drdy.c EXTI 同步桥接回归（场景 7）
        drdy_dir = tmpdir / "drdy"
        drdy_dir.mkdir()
        (drdy_dir / "FreeRTOS.h").write_text("#include <stdint.h>\ntypedef uint32_t UBaseType_t;\n")
        (drdy_dir / "task.h").write_text(
            "void test_enter_critical(void);\n"
            "void test_exit_critical(void);\n"
            "UBaseType_t test_enter_critical_isr(void);\n"
            "void test_exit_critical_isr(UBaseType_t saved);\n"
            "#define taskENTER_CRITICAL() test_enter_critical()\n"
            "#define taskEXIT_CRITICAL() test_exit_critical()\n"
            "#define taskENTER_CRITICAL_FROM_ISR() test_enter_critical_isr()\n"
            "#define taskEXIT_CRITICAL_FROM_ISR(s) test_exit_critical_isr(s)\n"
        )
        (drdy_dir / "cmsis_os2.h").write_text(
            "#include <stdint.h>\n"
            "typedef void *osThreadId_t;\n"
            "#define osFlagsWaitAny 0x00000000U\n"
            "#define osFlagsError   0x80000000U\n"
            "#define osFlagsErrorTimeout 0xFFFFFFFEU\n"
            "osThreadId_t osThreadGetId(void);\n"
            "uint32_t osThreadFlagsSet(osThreadId_t id, uint32_t flags);\n"
            "uint32_t osThreadFlagsWait(uint32_t flags, uint32_t options, uint32_t timeout);\n"
        )
        (drdy_dir / "main.h").write_text(
            "#include <stdint.h>\n"
            "#define INT1_ACCEL_Pin ((uint16_t)0x0010U)\n"
            "#define INT1_GRYO_Pin  ((uint16_t)0x0020U)\n"
        )
        (drdy_dir / "user_dwt.h").write_text("#include <stdint.h>\nuint32_t dwt_get_cycles(void);\n")
        drdy_test_src = drdy_dir / "drdy_test.c"
        drdy_bin = drdy_dir / "drdy_test"
        drdy_test_src.write_text(r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "main.h"
#include "ins_drdy.h"

extern void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);

static uint32_t mock_cycles;
static uint32_t crit_depth;
static uint32_t isr_crit_depth;
static uint32_t flag_set_calls;
static uint32_t pending_flags;
static int dummy_task_a, dummy_task_b;
static osThreadId_t current_thread = &dummy_task_a;

void test_enter_critical(void) { crit_depth++; }
void test_exit_critical(void) { assert(crit_depth > 0U); crit_depth--; }
UBaseType_t test_enter_critical_isr(void) { isr_crit_depth++; return 0x50U; }
void test_exit_critical_isr(UBaseType_t saved) { assert(saved == 0x50U && isr_crit_depth > 0U); isr_crit_depth--; }
uint32_t dwt_get_cycles(void) { return mock_cycles; }
osThreadId_t osThreadGetId(void) { assert(crit_depth == 0U); return current_thread; }
uint32_t osThreadFlagsSet(osThreadId_t id, uint32_t flags)
{
    assert(isr_crit_depth == 0U && id != NULL && id == current_thread);
    flag_set_calls++;
    pending_flags |= flags;
    return pending_flags;
}
uint32_t osThreadFlagsWait(uint32_t flags, uint32_t options, uint32_t timeout)
{
    (void)options;
    assert(crit_depth == 0U && timeout == 5U);
    if ((pending_flags & flags) != 0U)
    {
        const uint32_t out = pending_flags;
        pending_flags &= ~flags;
        return out;
    }
    return osFlagsErrorTimeout;
}

int main(void)
{
    uint32_t cycles = 999U;

    /* 1. 调度器启动前 / 未绑定消费者时，EXTI 不得调用 RTOS API 也不置位挂起标志 */
    mock_cycles = 12345U;
    HAL_GPIO_EXTI_Callback(INT1_GRYO_Pin);
    HAL_GPIO_EXTI_Callback(INT1_ACCEL_Pin);
    assert(flag_set_calls == 0U && !ins_drdy_take_accel());

    /* 2. 绑定任务 A 后：超时返回 false，不改写输出时间戳 */
    ins_drdy_bind_current_task();
    assert(!ins_drdy_wait_gyro(5U, &cycles) && cycles == 999U);

    /* 3. 陀螺 DRDY 锁存精确 DWT 周期戳并唤醒；加速度 DRDY 原子置位且只消费一次 */
    mock_cycles = 168000U;
    HAL_GPIO_EXTI_Callback(INT1_GRYO_Pin);
    HAL_GPIO_EXTI_Callback(INT1_ACCEL_Pin);
    assert(flag_set_calls == 1U);
    assert(ins_drdy_wait_gyro(5U, &cycles) && cycles == 168000U);
    assert(ins_drdy_take_accel());
    assert(!ins_drdy_take_accel());

    /* 4. 误调用其他线程解绑不得清掉已绑定线程；本线程解绑后 ISR 静默忽略 */
    current_thread = &dummy_task_b;
    ins_drdy_unbind_current_task();
    current_thread = &dummy_task_a;
    mock_cycles = 336000U;
    HAL_GPIO_EXTI_Callback(INT1_GRYO_Pin);
    assert(flag_set_calls == 2U && ins_drdy_wait_gyro(5U, &cycles) && cycles == 336000U);

    ins_drdy_unbind_current_task();
    HAL_GPIO_EXTI_Callback(INT1_GRYO_Pin);
    HAL_GPIO_EXTI_Callback(INT1_ACCEL_Pin);
    assert(flag_set_calls == 2U && !ins_drdy_take_accel());
    assert(crit_depth == 0U && isr_crit_depth == 0U);
    puts("场景7 ins_drdy EXTI 同步桥接: 启动前静默/时间戳锁存/加计原子消费/超时/安全解绑 通过");
    return 0;
}
''')
        subprocess.run([
            "gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-fno-pie", "-no-pie",
            "-I", str(drdy_dir),
            "-I", str(ROOT / "user/control/imu"),
            str(drdy_test_src),
            str(ROOT / "user/control/imu/ins_drdy.c"),
            "-o", str(drdy_bin),
        ], check=True)
        subprocess.run([str(drdy_bin)], check=True)


if __name__ == "__main__":
    main()
