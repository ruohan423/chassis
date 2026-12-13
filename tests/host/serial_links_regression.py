#!/usr/bin/env python3
"""真实遥控/裁判模块与任务流程回归；UART、DMA、RTOS 由有界桩注入。"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def extract(text, name):
    start = re.search(r"^.*\b" + name + r"\([^;]*?\)\n\{", text, re.M).start()
    end = text.index("{", start) + 1
    depth = 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end] + "\n"


cmsis = r'''
#ifndef HOST_CMSIS_H
#define HOST_CMSIS_H
#include <stdint.h>
typedef void *osSemaphoreId_t;
int32_t osKernelLock(void);
int32_t osKernelUnlock(void);
int32_t osKernelRestoreLock(int32_t previous);
uint32_t osKernelGetTickCount(void);
uint32_t osKernelGetTickFreq(void);
int osSemaphoreAcquire(osSemaphoreId_t semaphore, uint32_t timeout);
int osSemaphoreRelease(osSemaphoreId_t semaphore);
#endif
'''
common = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <setjmp.h>
#include "cmsis_os2.h"
static uint32_t now_tick;
static int32_t lock_state;
int32_t osKernelLock(void) { int32_t old = lock_state; lock_state = 1; return old; }
int32_t osKernelUnlock(void) { lock_state = 0; return 0; }
int32_t osKernelRestoreLock(int32_t previous) { assert(previous == 0); lock_state = previous; return 0; }
uint32_t osKernelGetTickCount(void) { return now_tick; }
uint32_t osKernelGetTickFreq(void) { return 1000; }
int osSemaphoreRelease(osSemaphoreId_t semaphore) { assert(semaphore); return 0; }
typedef struct { unsigned unused; } UART_HandleTypeDef;
typedef struct {
    UART_HandleTypeDef *handle; uint8_t *buffer; uint16_t size;
    uint32_t read_count; volatile uint32_t wrap_count; volatile bool error_pending;
} uart_rx_t;
static UART_HandleTypeDef huart3, huart6;
static unsigned starts, fail_starts, step;
static uint8_t input_bytes[1024];
static uint16_t input_length;
static bool input_overrun;
static jmp_buf task_exit;
static bool uart_rx_start(uart_rx_t *rx)
{ starts++; rx->error_pending = false; return starts > fail_starts; }
static uint16_t uart_rx_read(uart_rx_t *rx, uint8_t *bytes, bool *overrun)
{
    assert(input_length <= rx->size); *overrun = input_overrun; input_overrun = false;
    memcpy(bytes, input_bytes, input_length); uint16_t length = input_length; input_length = 0; return length;
}
static uint32_t feed_tick;
static unsigned feeds;
#define WATCH_REMOTE 0U
#define WATCH_JUDGE 1U
static void watchdog_control_feed(unsigned source) { assert(source <= 1); feed_tick = now_tick; feeds++; }
static bool watchdog_is_expired(unsigned source) { return now_tick - feed_tick >= (source == WATCH_REMOTE ? 100U : 500U); }
'''
remote_text = (ROOT / 'user/module/remote/remote.c').read_text()
remote_task = (ROOT / 'user/task/remote_task/remote_task.c').read_text()
remote = common + r'''
#define CHASSIS_STOP 0U
#define CHASSIS_FREE_UNLIMITED 1U
#define CHASSIS_FOLLOW_UNLIMITED 2U
#define CHASSIS_SPIN_UNLIMITED 3U
#define CHASSIS_FREE 4U
#define CHASSIS_AUTO 5U
#define CHASSIS_SPIN 6U
static unsigned actChassis, notifications, resets;
static bool latched_timeout;
static void *RemoteSemHandle = (void *)1;
static void CanCom_NotifyRemote(void) { notifications++; }
static void __set_FAULTMASK(unsigned mask) { assert(mask == 1); }
static void HAL_NVIC_SystemReset(void) { resets++; longjmp(task_exit, 2); }
'''
remote += remote_text
remote += remote_task[remote_task.index('#define REMOTE_SEMAPHORE_WAIT_MS'):remote_task.index('void Remote_Task')]
for name in ('Remote_Task', 'process_received_data', 'on_remote', 'on_mouse_key', 'on_stop'):
    remote += extract(remote_task, name)
remote += r'''
static void pack_remote(uint8_t *bytes, unsigned s1, unsigned s2, unsigned channel)
{
    memset(bytes, 0, 18);
    uint64_t bits = channel | ((uint64_t)1024 << 11) | ((uint64_t)1024 << 22) | ((uint64_t)1024 << 33);
    for (unsigned i = 0; i < 6; i++) bytes[i] = bits >> (8 * i);
    bytes[5] |= (s1 << 6) | (s2 << 4); bytes[17] = 4;
}
int osSemaphoreAcquire(osSemaphoreId_t semaphore, uint32_t timeout)
{
    assert(semaphore == RemoteSemHandle && timeout == 10); step++;
    if (fail_starts != 0)
    {
        now_tick = step * 10;
        if (step == 3) { pack_remote(input_bytes, 1, 1, 1400); input_length = 18; }
        if (step == 4) { assert(starts == 3 && feeds == 1 && rc_data.rc.ch0 == 1400); longjmp(task_exit, 1); }
        return 0;
    }
    if (latched_timeout)
    {
        if (step == 1) { now_tick = 10; pack_remote(input_bytes, 1, 2, 1024); input_length = 18; }
        else if (step == 2) { assert(stop_latched && actChassis == CHASSIS_STOP); now_tick = 110; }
        else { assert(stop_latched && actChassis == CHASSIS_STOP && !has_valid_frame && resets == 0); longjmp(task_exit, 1); }
        return 0;
    }
    switch (step)
    {
    case 1: now_tick = 10; pack_remote(input_bytes, 1, 1, 1200); input_length = 18; break;
    case 2: assert(feeds == 1 && actChassis == CHASSIS_FREE_UNLIMITED); now_tick = 20; remote_uart_rx.error_pending = true; break;
    case 3: assert(rc_data.rc.ch0 == 1200 && !stop_latched); now_tick = 30; input_overrun = true; break;
    case 4: assert(rc_data.rc.ch0 == 1200 && !stop_latched); now_tick = 110; break;
    case 5:
        assert(actChassis == CHASSIS_FREE_UNLIMITED && remote_lost && rc_data.rc.ch0 == 1024 && !stop_latched && resets == 0);
        now_tick = 120; pack_remote(input_bytes, 1, 1, 1300); input_length = 18; break;
    default:
        assert(feeds == 2 && actChassis == CHASSIS_FREE_UNLIMITED && !remote_lost && rc_data.rc.ch0 == 1300 && resets == 0);
        longjmp(task_exit, 1);
    }
    return 0;
}
int main(void)
{
    uint8_t bytes[18];
    Remote_RegisterCallbacks(on_remote, on_mouse_key, on_stop);
    for (unsigned split = 0; split <= 18; split++)
    {
        remote_clear(); frame_length = 0; stop_latched = false;
        pack_remote(bytes, 1, 1, 1200); process_received_data(bytes, split); process_received_data(bytes + split, 18 - split);
        assert(rc_data.rc.ch0 == 1200 && frame_length == 0 && actChassis == CHASSIS_FREE_UNLIMITED);
    }
    for (unsigned s1 = 1; s1 <= 3; s1++)
    {
        pack_remote(bytes, s1, 1, 1200); process_received_data(bytes, 18); assert(actChassis == s1);
        pack_remote(bytes, s1, 3, 1200); process_received_data(bytes, 18); assert(actChassis == s1 + 3);
    }
    pack_remote(bytes, 1, 1, 363); assert(!remote_frame_valid(bytes));
    pack_remote(bytes, 1, 1, 364); assert(remote_frame_valid(bytes));
    pack_remote(bytes, 1, 1, 1684); assert(remote_frame_valid(bytes));
    pack_remote(bytes, 1, 1, 1685); assert(!remote_frame_valid(bytes));
    pack_remote(bytes, 0, 1, 1024); assert(!remote_frame_valid(bytes));
    pack_remote(bytes, 1, 0, 1024); assert(!remote_frame_valid(bytes));
    starts = step = feeds = notifications = resets = 0; feed_tick = 0; stop_latched = false;
    if (setjmp(task_exit) == 0) Remote_Task(NULL);
    assert(starts == 2 && notifications == 3 && lock_state == 0);
    puts("PASS 遥控: 19 个分片点、六种模式、通道/拨杆边界、瞬态 RX 错误/溢出不锁存、100ms 进入 HOLD 与直接重连");
    pack_remote(bytes, 1, 2, 1024); process_received_data(bytes, 18); assert(stop_latched && actChassis == CHASSIS_STOP);
    pack_remote(bytes, 1, 3, 1024); process_received_data(bytes, 18); assert(actChassis == CHASSIS_STOP && resets == 0);
    if (setjmp(task_exit) == 0) { pack_remote(bytes, 1, 1, 1024); process_received_data(bytes, 18); assert(false); }
    assert(resets == 1); (void)huart6;
    puts("PASS 遥控: 只有有效 s2=2 锁存、s2=3 不恢复、s2=1 请求复位");
    starts = step = feeds = 0; feed_tick = now_tick = 0; stop_latched = false; fail_starts = 2;
    if (setjmp(task_exit) == 0) Remote_Task(NULL);
    assert(lock_state == 0);
    puts("PASS 遥控: 连续两次 RX 启动失败后的任务重试与新帧恢复");
    starts = step = feeds = resets = 0; feed_tick = now_tick = 0;
    stop_latched = false; fail_starts = 0; latched_timeout = true;
    if (setjmp(task_exit) == 0) Remote_Task(NULL);
    assert(lock_state == 0 && actChassis == CHASSIS_STOP);
    puts("PASS 遥控: 急停锁存后再失联仍保持 STOP，不进入带输出的 HOLD");
}
'''
# 裁判用完整模块及真实任务，独立进程避免模块内部静态状态相互干扰。
judge = common + (ROOT / 'user/module/judge/judge.c').read_text()
judge_task = (ROOT / 'user/task/judge_task/judge_task.c').read_text()
judge += '\n#define process_transmit host_process_transmit\n'
judge += judge_task[judge_task.index('#define JUDGE_DMA_BUFFER_SIZE'):judge_task.index('void Judge_Task')]
judge += extract(judge_task, 'Judge_Task')
judge += r'''
static unsigned transmit_calls;
static void process_transmit(uint32_t tick) { assert(tick == now_tick); transmit_calls++; }
static uint8_t wire_crc8(const uint8_t *bytes, unsigned length)
{
    uint8_t crc = 0xFF;
    for (unsigned i = 0; i < length; i++)
    { crc ^= bytes[i]; for (unsigned b = 0; b < 8; b++) crc = (crc >> 1) ^ ((crc & 1) ? 0x8C : 0); }
    return crc;
}
static uint16_t wire_crc16(const uint8_t *bytes, unsigned length)
{
    uint16_t crc = 0xFFFF;
    for (unsigned i = 0; i < length; i++)
    { crc ^= bytes[i]; for (unsigned b = 0; b < 8; b++) crc = (crc >> 1) ^ ((crc & 1) ? 0x8408 : 0); }
    return crc;
}
static unsigned pack_judge(uint8_t *bytes, unsigned cmd, unsigned length, uint8_t fill)
{
    memset(bytes, fill, length + 9); bytes[0] = 0xA5; bytes[1] = length; bytes[2] = length >> 8;
    bytes[3] = 1; bytes[4] = wire_crc8(bytes, 4); bytes[5] = cmd; bytes[6] = cmd >> 8;
    uint16_t crc = wire_crc16(bytes, length + 7); bytes[length + 7] = crc; bytes[length + 8] = crc >> 8;
    return length + 9;
}
osSemaphoreId_t JudgeSemHandle = (void *)2;
int osSemaphoreAcquire(osSemaphoreId_t semaphore, uint32_t timeout)
{
    assert(semaphore == JudgeSemHandle && timeout == 10); step++;
    if (fail_starts != 0)
    {
        now_tick = step * 10;
        if (step == 3) input_length = pack_judge(input_bytes, 0x0201, 17, 9);
        if (step == 4) { assert(starts == 3 && feeds == 1 && judge_data.robot_status.robot_id == 9); longjmp(task_exit, 1); }
        return 0;
    }
    switch (step)
    {
    case 1: now_tick = 10; input_length = pack_judge(input_bytes, 0x0201, 17, 7); break;
    case 2: assert(feeds == 1 && judge_data.robot_status.robot_id == 7); now_tick = 20; judge_uart_rx.error_pending = true; break;
    case 3: assert(judge_data.robot_status.robot_id == 7); now_tick = 30; input_overrun = true; break;
    case 4: assert(judge_data.robot_status.robot_id == 7); now_tick = 510; break;
    case 5: assert(judge_data.valid_mask == 0); now_tick = 520; input_length = pack_judge(input_bytes, 0x0201, 17, 8); break;
    default:
        assert(feeds == 2 && judge_data.robot_status.robot_id == 8 && transmit_calls == 5); longjmp(task_exit, 1);
    }
    return 0;
}
int main(void)
{
    uint8_t bytes[127], tail[127];
    for (unsigned i = 0; i < sizeof(commands) / sizeof(commands[0]); i++)
    {
        unsigned length = commands[i].id == JUDGE_DATA_INTERACTION ? 6 : commands[i].size;
        unsigned size = pack_judge(bytes, commands[i].command, length, 7);
        for (unsigned split = 0; split <= size; split++)
        {
            judge_clear(); assert(judge_receive(bytes, split, 100) == (split == size));
            assert(judge_receive(bytes + split, size - split, 101) == (split != size));
            assert(judge_data.valid_mask == (1UL << commands[i].id));
        }
    }
    unsigned size = pack_judge(bytes, 0x0201, 17, 7);
    for (unsigned bit = 0; bit < size * 8; bit++)
    {
        judge_clear(); bytes[bit / 8] ^= 1U << (bit % 8);
        assert(!judge_receive(bytes, size, 1) && judge_data.valid_mask == 0);
        bytes[bit / 8] ^= 1U << (bit % 8);
        assert(judge_receive(bytes, size, 2) && judge_data.robot_status.robot_id == 7);
    }
    judge_clear(); assert(judge_receive(bytes, size, UINT32_MAX - 99U));
    assert(judge_is_fresh(&judge_data, JUDGE_DATA_ROBOT_STATUS, 199) && !judge_is_fresh(&judge_data, JUDGE_DATA_ROBOT_STATUS, 200));
    judge_reset_parser(); assert(judge_data.valid_mask != 0);
    for (unsigned length = 0; length <= 118; length++)
    {
        judge_clear(); size = pack_judge(bytes, 0x0301, length, 0x55);
        assert(judge_receive(bytes, size, 1) == (length >= 6));
        if (length >= 6) assert(judge_data.interaction_length == length - 6);
    }
    judge_clear(); size = pack_judge(bytes, 0x0201, 17, 7); assert(judge_receive(bytes, size, 1));
    size = pack_judge(bytes, 0x0301, 118, 0x55); assert(judge_receive(bytes, size, 2));
    size = pack_judge(bytes, 0x0301, 6, 0x66); assert(judge_receive(bytes, size, 3));
    for (unsigned i = 0; i < 112; i++) assert(judge_data.interaction.user_data[i] == 0);
    uint8_t request[112]; memset(request, 0x55, sizeof(request));
    judge_send_interaction(0x120, 0x8080, request, 112); size = judge_pack_tx(tail, 10); assert(size == 127);
    assert(wire_crc8(tail, 4) == tail[4] && wire_crc16(tail, 125) == (uint16_t)(tail[125] | tail[126] << 8));
    assert(tail[9] == 7 && tail[10] == 0 && judge_pack_tx(tail, 10) == 0);
    judge_send_interaction(0x120, 0x8080, request, 113); assert(judge_pack_tx(tail, 10) == 0);
    judge_send_interaction(0x120, 0x8080, request, 4); assert(judge_pack_tx(tail, 301) == 0);
    starts = step = feeds = transmit_calls = 0; feed_tick = 0;
    if (setjmp(task_exit) == 0) Judge_Task(NULL);
    assert(starts == 2 && lock_state == 0); (void)huart3;
    puts("PASS 裁判: 18 种命令全部分片、208 个单比特错误、交互长度 0..118、短帧清残留、CRC 独立校验、300ms 新鲜度/tick 回绕、500ms 清零与重连");
    starts = step = feeds = transmit_calls = 0; feed_tick = now_tick = 0; fail_starts = 2;
    if (setjmp(task_exit) == 0) Judge_Task(NULL);
    assert(lock_state == 0);
    puts("PASS 裁判: 连续两次 RX 启动失败后的任务重试与新帧恢复");
}
'''
with tempfile.TemporaryDirectory(prefix='sentry-serial-links-') as tmp:
    directory = Path(tmp)
    (directory / 'cmsis_os2.h').write_text(cmsis)
    for name, source in {'remote': remote, 'judge': judge}.items():
        path, binary = directory / (name + '.c'), directory / name
        path.write_text(source)
        subprocess.run(['gcc', '-std=gnu11', '-Wall', '-Wextra', '-Werror',
                        '-fsanitize=address,undefined', '-fno-pie', '-no-pie',
                        '-I', str(directory), '-I', str(ROOT / 'user/module/remote'),
                        '-I', str(ROOT / 'user/module/judge'), str(path), '-o', str(binary)], check=True)
        subprocess.run([str(binary)], check=True)
