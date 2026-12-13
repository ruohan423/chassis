#!/usr/bin/env python3
"""未接入构建的旧 USB 模块：真实函数配旧云台接口隔离回归，另测当前接口不兼容。
只替代端点驱动与旧接口，不证明当前固件 USB 集成、硬件或 ISR 时序。
"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def extract(signature):
    text = (ROOT / 'user/test/usb_commun.c').read_text()
    start = text.index(signature + '\n{')
    end = text.index('{', start) + 1
    depth = 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[start:end] + '\n'


support = r'''
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include "usb_commun.h"
#define CDC_DATA_FS_OUT_PACKET_SIZE 64U
#define USBD_STATE_CONFIGURED 1U
#define USBD_OK 0U
#define USB_CONTROL_FRAME_HEADER 0x1002U
#define USB_SENTRY_FRAME_HEADER 0x1003U
#define USB_CONTROL_FRAME_SIZE sizeof(receive_cmd_t)
#define USB_SENTRY_FRAME_SIZE sizeof(receive_sentry_t)
#define CAN_COMMUN_GIMBAL_TIMEOUT_MS 20U
static struct { unsigned dev_state; void *pClassData; } hUsbDeviceFS = {1, (void *)1};
static unsigned set_calls, arm_calls, set_result, arm_result, gimbal_calls, sentry_calls;
static unsigned critical_depth;
static uint32_t clock_tick;
static void taskENTER_CRITICAL(void) { critical_depth++; }
static void taskEXIT_CRITICAL(void) { assert(critical_depth); critical_depth--; }
static int32_t osKernelLock(void) { return 0; }
static int32_t osKernelRestoreLock(int32_t old) { assert(old == 0); return 0; }
static uint32_t osKernelGetTickCount(void) { return clock_tick; }
static int USBD_CDC_SetRxBuffer(void *dev, uint8_t *buf)
{ assert(dev == &hUsbDeviceFS && buf); set_calls++; return set_result; }
static int USBD_CDC_ReceivePacket(void *dev)
{ assert(dev == &hUsbDeviceFS); arm_calls++; return arm_result; }
typedef struct { bool pitch_cmd; uint8_t gimabal_model; bool activate_energy;
float gimabal_tar_angle, gimabal_pat_angle; } gimbal_active_t;
static gimbal_active_t gimbal_command;
static void can_update_gimbal(const gimbal_active_t *data)
{ gimbal_calls++; gimbal_command = *data; }
static void judge_send_sentry(const sentry_cmd_t *data)
{ assert(data); sentry_calls++; }
static uint8_t receive_buffer[CDC_DATA_FS_OUT_PACKET_SIZE];
static uint8_t *volatile receive_endpoint_buffer;
static volatile uint32_t receive_length;
static volatile bool receive_reset_pending, receive_error_pending;
static uint8_t receive_frame[USB_CONTROL_FRAME_SIZE], receive_frame_length;
static uint32_t last_receive_tick;
static receive_cmd_t received_command;
static bool command_pending;
static send_cmd_t chassis_packet, sent_packet;
volatile float usb_chassis_yaw, usb_chassis_wz;
volatile bool usb_imu_valid;
static struct { uint32_t tick; bool online, pitch_status, energy_mechanis_done; } gimbal_data;
static bool usb_transmit(uint8_t *buf, uint16_t len)
{ assert(len == sizeof(sent_packet)); memcpy(&sent_packet, buf, len); return true; }
'''
functions = ''.join(extract(signature) for signature in [
    'void usb_update_imu(float yaw_rad, float yaw_rate)',
    'static bool usb_send_chassis(uint32_t now_tick)',
    'void usb_receive_reset(void)',
    'void usb_rx_isr(uint8_t *buffer, uint32_t length)',
    'void usb_receive_process(uint32_t now_tick, uint32_t frame_timeout_ticks)',
    'bool usb_read_command(receive_cmd_t *command)',
])
tests = r'''
static void deliver(const void *data, uint32_t len, uint32_t tick)
{ usb_rx_isr((uint8_t *)data, len); usb_receive_process(tick, 50); assert(!critical_depth); }
static receive_cmd_t make_command(float x)
{
    receive_cmd_t c = {0}; c.frame_header = 0x1002; c.eof = 0xA5;
    c.data.x = x; c.data.chassis_behavior = 1; c.data.gimabal_tar_angle = 0.2f;
    return c;
}
int main(void)
{
    assert(sizeof(receive_cmd_t) == 44 && sizeof(receive_sentry_t) == 16);
    receive_cmd_t c = make_command(1), out;
    assert(!usb_read_command(&out));
    /* 所有分片位置均保持完整载荷，单次读取后不重复消费。 */
    for (unsigned split = 1; split < sizeof(c); split++)
    {
        usb_receive_reset(); usb_receive_process(100, 50);
        deliver(&c, split, 101); assert(!usb_read_command(&out));
        deliver((uint8_t *)&c + split, sizeof(c) - split, 102);
        assert(usb_read_command(&out) && !memcmp(&c, &out, sizeof(c)));
        assert(!usb_read_command(&out));
    }
    /* 短哨兵帧和控制帧同一 OUT 包顺序处理。 */
    receive_sentry_t s = { .frame_header = 0x1003, .eof = 0xA5 };
    uint8_t mixed[60]; memcpy(mixed, &s, 16); memcpy(mixed + 16, &c, 44);
    unsigned old_sentry = sentry_calls;
    deliver(mixed, sizeof(mixed), 103);
    assert(sentry_calls == old_sentry + 1 && usb_read_command(&out));
    /* 无 CRC 协议：仅帧尾和枚举校验；噪声滑窗后能直接接收下一正常帧。 */
    uint8_t noise[4] = {0xFE, 0xED, 0x12, 0x34};
    deliver(noise, sizeof(noise), 104); deliver(&c, sizeof(c), 105);
    assert(usb_read_command(&out));
    c.eof = 0; deliver(&c, sizeof(c), 106); assert(!usb_read_command(&out));
    c = make_command(2); deliver(&c, sizeof(c), 107); assert(usb_read_command(&out));
    for (unsigned value = 5; value <= 9; value++)
    {
        if (value == 7 || value == 8) continue;
        c.data.chassis_behavior = value;
        deliver(&c, sizeof(c), 108); assert(!usb_read_command(&out));
        c = make_command(3); deliver(&c, sizeof(c), 109); assert(usb_read_command(&out));
    }
    c.data.gimabal_model = 3; deliver(&c, 44, 110); assert(!usb_read_command(&out));
    c = make_command(4);
    /* 半帧超时与 tick 回绕不能组成旧新拼接帧。 */
    deliver(&c, 20, UINT32_MAX - 24U);
    deliver((uint8_t *)&c + 20, 24, 25U); assert(!usb_read_command(&out));
    deliver(&c, 44, 26); assert(usb_read_command(&out));
    /* 长度超限只清解析器，下一完整帧直接恢复。 */
    uint8_t oversize[65] = {0}; deliver(&c, 20, 27);
    deliver(oversize, 65, 28); assert(!usb_read_command(&out));
    deliver(&c, 44, 29); assert(usb_read_command(&out));
    /* 重装失败不能再次消费旧包；稍后重装成功再处理下一包。 */
    arm_result = 1; deliver(&c, 44, 30); assert(usb_read_command(&out));
    unsigned calls = gimbal_calls;
    usb_receive_process(31, 50); assert(gimbal_calls == calls && !usb_read_command(&out));
    arm_result = 0; usb_receive_process(32, 50); assert(!receive_endpoint_buffer);
    deliver(&c, 44, 33); assert(usb_read_command(&out));
    set_result = 1; deliver(&c, 44, 34); assert(usb_read_command(&out));
    calls = arm_calls; usb_receive_process(35, 50); assert(arm_calls == calls);
    set_result = 0; usb_receive_process(36, 50); assert(!receive_endpoint_buffer);
    /* 断线/显式复位不泄露未消费命令。 */
    deliver(&c, 44, 37); hUsbDeviceFS.dev_state = 0;
    assert(!usb_read_command(&out)); usb_receive_process(38, 50);
    hUsbDeviceFS.dev_state = 1; assert(!usb_read_command(&out));
    deliver(&c, 44, 39); usb_receive_reset(); assert(!usb_read_command(&out));
    usb_receive_process(40, 50);
    /* 非有限云台角不触发 CAN；原始底盘载荷的验证属于消费者边界。 */
    calls = gimbal_calls; c.data.gimabal_tar_angle = NAN;
    deliver(&c, 44, 41); assert(gimbal_calls == calls && usb_read_command(&out));
    c.data.gimabal_tar_angle = 0; c.data.x = NAN;
    deliver(&c, 44, 42); assert(usb_read_command(&out) && isnan(out.data.x));
    /* 真实状态组包保持 ABI；该旧接口没有时间戳或 invalid 入口。 */
    usb_update_imu(0.3f, 0.4f); clock_tick = 50;
    assert(usb_send_chassis(50) && sent_packet.data.chassis_yaw == 0.3f);
    clock_tick = 1000; assert(usb_send_chassis(1000));
    assert(sent_packet.data.chassis_yaw == 0.3f); /* 记录旧样本仍会被标成新帧。 */
    assert(gimbal_command.gimabal_tar_angle == 0 && set_calls && arm_calls);
    puts("USB: 43个分片、混合帧、噪声、帧尾/枚举错误、超时/回绕、溢出、重装失败、断连、恢复通过");
    puts("USB边界观察: 无CRC；NaN底盘载荷向消费者发布；姿态停更950ms仍发送旧姿态");
}
'''
with tempfile.TemporaryDirectory(prefix='sentry-usb-regression-') as directory:
    directory = Path(directory)
    (directory / 'judge.h').write_text('#include <stdint.h>\ntypedef struct { uint32_t command; } sentry_cmd_t;\n')
    source = directory / 'usb.c'
    source.write_text(support + functions + tests)
    binary = directory / 'usb'
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                    '-fsanitize=address,undefined', '-fno-pie', '-no-pie',
                    '-I' + str(directory), '-I' + str(ROOT / 'user/test'),
                    str(source), '-lm', '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
    # 使用当前真实类型单独验证旧 USB initializer，不能用旧形状桩掩盖集成失败。
    can_header = (ROOT / 'user/control/commun/can_commun.h').read_text()
    end = can_header.index('} gimbal_active_t;') + len('} gimbal_active_t;')
    start = can_header.rindex('typedef struct', 0, end)
    probe = directory / 'interface.c'
    probe.write_text('#include <stdint.h>\n' + can_header[start:end]
                     + '\ngimbal_active_t active = { .activate_energy = 1 };\n')
    result = subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsyntax-only',
                             str(probe)], capture_output=True, text=True)
    if result.returncode:
        assert 'activate_energy' in result.stderr
        print('确认集成缺口: 当前 gimbal_active_t 无 activate_energy，旧 USB 代码不能直接编译接入')
    else:
        print('当前云台接口已兼容旧 USB activate_energy 字段')
    cmake = (ROOT / 'CMakeLists.txt').read_text()
    if 'usb_commun.c' not in cmake or 'usbcom_task.c' not in cmake:
        print('范围限制: CMakeLists.txt 未将旧 USB 收发模块及任务加入当前目标；上述不是活动固件集成通过')
