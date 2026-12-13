#!/usr/bin/env python3
"""真实软件看门狗/监督任务回归；硬件 IWDG 仅验证调用策略，不验证寄存器。"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def extract(path, signature):
    text = (ROOT / path).read_text()
    start = text.index(signature + '\n{')
    end = text.index('{', start) + 1
    depth = 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[start:end] + '\n'


support = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <setjmp.h>
#include "watchdog_control.h"
typedef struct { uint32_t last_feed_tick, timeout_ms; } watchdog_swdg_t;
#define configTICK_RATE_HZ 1000U
#define JUDGE_LINK_TIMEOUT_MS 500U
static uint32_t clock_tick;
static unsigned critical_depth;
static uint32_t osKernelGetTickCount(void) { return clock_tick; }
static void taskENTER_CRITICAL(void) { critical_depth++; }
static void taskEXIT_CRITICAL(void) { assert(critical_depth); critical_depth--; }
'''
functions = ''.join(extract('user/module/watchdog/watchdog.c', signature) for signature in [
    'void watchdog_swdg_init(watchdog_swdg_t *watchdog, uint32_t timeout_ms)',
    'void watchdog_swdg_feed(watchdog_swdg_t *watchdog)',
    'bool watchdog_swdg_expired(const watchdog_swdg_t *watchdog)',
])
control = (ROOT / 'user/control/watchdog/watchdog_control.c').read_text()
control = control[control.index('#define REMOTE_WATCHDOG_TIMEOUT_MS'):]
task_support = r'''
#define HAL_IWDG_MODULE_ENABLED
#define BOARD_LED_BLUE 0U
#define BOARD_LED_GREEN 1U
#define BOARD_LED_RED 2U
#define WATCHDOG_TASK_PERIOD_MS 2U
static bool leds[3], init_ok = true, refresh_ok = true;
static unsigned init_calls, refresh_calls;
static jmp_buf task_exit;
static bool watchdog_iwdg_init(void) { init_calls++; return init_ok; }
static bool watchdog_iwdg_refresh(void) { refresh_calls++; return refresh_ok; }
static void board_led_set(unsigned led, bool on) { assert(led < 3); leds[led] = on; }
static void osDelayUntil(uint32_t tick) { assert(tick == clock_tick + 2); longjmp(task_exit, 1); }
static void run_task_once(void) { if (!setjmp(task_exit)) Watchdog_Task(NULL); }
'''
task = extract('user/task/watch_task/watch_task.c', 'void Watchdog_Task(void *argument)')
# 任务调用函数须先声明。
task_support = task_support.replace('static void run_task_once', 'void Watchdog_Task(void *argument);\nstatic void run_task_once')
tests = r'''
int main(void)
{
    const uint32_t limits[WATCH_COUNT] = {100, 100, 500, 200, 200};
    for (unsigned source = 0; source < WATCH_COUNT; source++)
        assert(watchdog_is_expired(source));
    watchdog_swdg_t local; clock_tick = 100; watchdog_swdg_init(&local, 10);
    assert(!watchdog_swdg_expired(&local));
    for (unsigned source = 0; source < WATCH_COUNT; source++)
    {
        clock_tick = UINT32_MAX - 49U; watchdog_control_feed(source);
        clock_tick += limits[source] - 1; assert(!watchdog_is_expired(source));
        clock_tick++; assert(watchdog_is_expired(source));
        watchdog_control_feed(source); assert(!watchdog_is_expired(source));
        assert(!critical_depth);
    }
    /* 独立源过期，不连带清其他链路。 */
    clock_tick = 2000; watchdog_control_feed(WATCH_REMOTE);
    clock_tick = 2050; watchdog_control_feed(WATCH_IMU);
    clock_tick = 2100;
    assert(watchdog_is_expired(WATCH_REMOTE) && !watchdog_is_expired(WATCH_IMU));
    watchdog_control_feed(WATCH_HOST); run_task_once();
    assert(!leds[BOARD_LED_BLUE] && leds[BOARD_LED_RED] && leds[BOARD_LED_GREEN]);
    puts("健康: 首次未喂、所有源临界超时、tick回绕、独立过期、重喂恢复、灯态通过");
    /* 明确保留复现：只开监督任务即使关键任务已过期，也会刷新硬件狗。 */
    unsigned before = refresh_calls;
    clock_tick = 4000; run_task_once();
    assert(watchdog_is_expired(WATCH_IMU) && refresh_calls == before + 1);
    init_ok = false; refresh_ok = false; before = refresh_calls;
    run_task_once(); assert(refresh_calls == before + 1 && init_calls == 3);
    puts("已知监督合同缺口复现: 所有源过期仍刷新IWDG；初始化/刷新失败被忽略");
    assert(!critical_depth);
}
'''
with tempfile.TemporaryDirectory(prefix='sentry-health-regression-') as directory:
    directory = Path(directory)
    source = directory / 'health.c'
    source.write_text(support + functions + control + task_support + task + tests)
    binary = directory / 'health'
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                    '-fsanitize=address,undefined', '-fno-pie', '-no-pie',
                    '-I' + str(ROOT / 'user/control/watchdog'),
                    str(source), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
