#!/usr/bin/env python3
"""真实底盘任务、控制器、PID、QCP 与反馈函数回归；总线/功率设备接口替代。
不验证 CAN 实际提交、机械响应、动态功率保护及 RTOS 实时性。
"""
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
#include <string.h>
#include <math.h>
#include <setjmp.h>
#include "chassis.h"
#include "chassis_port.h"
#include "world_heading.h"
#include "world_heading_config.h"
#include "watchdog_control.h"
#define CAN_COMMUN_GIMBAL_TIMEOUT_MS 20U
#define TWO_PI 6.28318530718f
#define JUDGE_DATA_ROBOT_STATUS 0U
#define JUDGE_DATA_POWER_HEAT 1U
#define CHASSIS_TASK_PERIOD_MS 2U
#define CHASSIS_START_RETRY_MS 100U
#define CHASSIS_STICK_X_DIRECTION 1.0f
#define CHASSIS_STICK_Y_DIRECTION (-1.0f)
#define CHASSIS_STICK_FULL_SCALE 660.0f
#define RC_STICK_OFFSET 1024
static uint32_t clock_tick;
static int32_t lock_result;
static unsigned critical_depth, send_calls, nav_feeds, delay_calls;
static bool world_online, port_ready = true, send_ok = true;
typedef struct { uint32_t last_feed_tick, timeout_ms; } watchdog_swdg_t;
#define configTICK_RATE_HZ 1000U
#define JUDGE_LINK_TIMEOUT_MS 500U
static float sent_output[4];
static int32_t osKernelLock(void) { return lock_result; }
static int32_t osKernelRestoreLock(int32_t old) { assert(old == 0); return 0; }
static uint32_t osKernelGetTickCount(void) { return clock_tick; }
static uint32_t osKernelGetTickFreq(void) { return 1000; }
static void taskENTER_CRITICAL(void) { critical_depth++; }
static void taskEXIT_CRITICAL(void) { assert(critical_depth); critical_depth--; }
imu_data_t imu_data;
world_heading_t world_heading_data;
typedef struct { uint32_t tick; bool online, angle_valid; float yaw_angle_rad; } gimbal_data_t;
static gimbal_data_t gimbal_data;
typedef struct { bool online, error, output_on; float chassis_power_w; uint8_t cap_energy; } supercap_data_t;
static void supercap_get_data(supercap_data_t *out) { memset(out, 0, sizeof(*out)); }
static struct { struct { unsigned chassis_power_limit; } robot_status;
struct { unsigned buffer_energy; } power_heat; } judge_data;
static bool judge_is_fresh(const void *data, unsigned id, uint32_t tick)
{ (void)data; (void)id; (void)tick; return false; }
static float motor_directions[4] = {1, 1, 1, 1};
static struct { struct { int16_t TorqueCurrent, Speed; uint8_t temp; int32_t Angle; uint16_t MchanicalAngle; } raw;
bool has_feedback; uint32_t feedback_tick; } motor_state[4];
bool chassis_port_init(void) { return port_ready; }
bool chassis_port_send(const float output[4])
{ for (unsigned i = 0; i < 4; i++) assert(isfinite(output[i]));
memcpy(sent_output, output, sizeof(sent_output)); send_calls++; return send_ok; }
void chassis_port_supercap(uint16_t power, uint16_t energy, bool online, bool enable)
{ (void)power; (void)energy; (void)online; (void)enable; }
void chassis_power_init(float period) { assert(fabsf(period - 0.002f) < 1e-6f); }
void chassis_power_reset(void) {}
float chassis_power_limit(bool unlimited, bool boost, const chassis_feedback_t *f)
{ (void)unlimited; (void)boost; (void)f; return 1000; }
void chassis_power_protect(float output[4], const chassis_feedback_t *f) { (void)output; (void)f; }
static struct { struct { int16_t ch1, ch2, ch3; } rc; } rc_data;
bool remote_lost;
typedef struct { float vx, vy, wz; bool chassis_spin; } uart_receive_cmd_t;
static unsigned task_scenario;
static bool uart_read_command(uart_receive_cmd_t *out)
{
    if (task_scenario != 1) return false;
    *out = (uart_receive_cmd_t){ .vx = 1.0f };
    if (clock_tick == 2) out->vx = NAN;
    else if (clock_tick == 4) out->vy = INFINITY;
    else if (clock_tick == 6) out->wz = -INFINITY;
    return clock_tick == 0 || clock_tick == 2 || clock_tick == 4 || clock_tick == 6 || clock_tick == 202;
}
static void actual_watchdog_feed(watchdog_source_t source);
void watchdog_control_feed(watchdog_source_t source)
{ assert(source == WATCH_NAV); actual_watchdog_feed(source); nav_feeds++; }
void world_heading_nav(bool online) { world_online = online; }
static jmp_buf task_exit;
static void osDelayUntil(uint32_t next);
static void osDelay(uint32_t ticks);
'''
controller = '#include "' + str(ROOT / 'user/control/chassis/chassis.c') + '"\n'
functions = (extract('user/control/heading/world_heading.c', 'bool imu_is_fresh(uint32_t now_tick)')
    + extract('user/control/heading/world_heading.c', 'bool world_heading_is_fresh(uint32_t now_tick)'))
functions += extract('user/control/chassis/chassis_port.c',
                     'void chassis_port_feedback(uint32_t tick, bool use_world_heading, chassis_feedback_t *feedback)')
functions += ''.join(extract('user/module/watchdog/watchdog.c', signature) for signature in [
    'void watchdog_swdg_feed(watchdog_swdg_t *watchdog)',
    'bool watchdog_swdg_expired(const watchdog_swdg_t *watchdog)',
])
watchdog_control = (ROOT / 'user/control/watchdog/watchdog_control.c').read_text()
watchdog_control = watchdog_control[watchdog_control.index('#define REMOTE_WATCHDOG_TIMEOUT_MS'):]
functions += watchdog_control.replace('void watchdog_control_feed(watchdog_source_t source)',
                                      'static void actual_watchdog_feed(watchdog_source_t source)')
functions += extract('user/task/chassis_task/chassis_task.c', 'void Chassis_Task(void *argument)')
tests = r'''
static bool zero_output(void)
{ for (unsigned i = 0; i < 4; i++) if (fabsf(sent_output[i]) > 1e-6f) return false; return true; }
static void refresh_sources(uint32_t tick)
{
    clock_tick = tick; imu_data.tick = tick; imu_data.valid = true;
    world_heading_data.tick = tick;
    for (unsigned i = 0; i < 4; i++) motor_state[i].feedback_tick = tick;
}
static void osDelayUntil(uint32_t next)
{
    assert(!critical_depth && next == clock_tick + 2);
    if (task_scenario == 1)
    {
        if (clock_tick < 200) { assert(world_online && nav_feeds == 1 && !zero_output()); }
        else if (clock_tick == 200) { assert(!world_online && nav_feeds == 1 && zero_output()); }
        else if (clock_tick == 202) { assert(world_online && nav_feeds == 2 && !zero_output()); longjmp(task_exit, 1); }
        refresh_sources(next);
    }
    else if (task_scenario == 3)
    {
        assert(actChassis == CHASSIS_FREE);
        if (clock_tick == 500) { assert(!hold_active && !zero_output()); remote_lost = true; }
        else if (clock_tick == 502) { assert(hold_active && zero_output()); motor_state[0].raw.Angle += 1000; }
        else if (clock_tick == 504) { assert(hold_active && sent_output[0] < 0); remote_lost = false; }
        else { assert(clock_tick == 506 && !hold_active && !zero_output()); longjmp(task_exit, 1); }
        refresh_sources(next);
    }
    else longjmp(task_exit, 1);
}
static void osDelay(uint32_t ticks)
{ assert(ticks == 100 && !world_online); delay_calls++; port_ready = true; refresh_sources(clock_tick + ticks); }
int main(void)
{
    for (unsigned i = 0; i < 4; i++) motor_state[i].has_feedback = true;
    rc_data.rc.ch1 = rc_data.rc.ch2 = rc_data.rc.ch3 = RC_STICK_OFFSET;
    world_heading_data.aligned = true; refresh_sources(0);
    assert(chassis_init(0.002f));
    chassis_command_t c = { .stick_x = 0.2f, .stick_wz = 0.1f, .nav_online = true,
        .nav_vx = 1.0f, .nav_wz = 0.2f, .nav_behavior = CHASSIS_BEHAVIOR_TRANSLATE };
    chassis_feedback_t f; chassis_velocity_t target;
    /* 模式输入选择：FREE/FOLLOW/SPIN 只读摇杆，AUTO 只读导航。 */
    const chassis_mode_t modes[] = {CHASSIS_FREE, CHASSIS_FREE_UNLIMITED,
        CHASSIS_FOLLOW_UNLIMITED, CHASSIS_SPIN, CHASSIS_SPIN_UNLIMITED, CHASSIS_AUTO};
    for (unsigned i = 0; i < sizeof(modes) / sizeof(modes[0]); i++)
    {
        actChassis = modes[i]; chassis_port_feedback(0, actChassis == CHASSIS_AUTO, &f);
        resolve_target(actChassis, &c, &f, &target);
        assert(fabsf(target.vx - (actChassis == CHASSIS_AUTO ? c.nav_vx : c.stick_x * CHASSIS_MAX_TRANSLATION_MPS)) < 1e-5f);
        assert(chassis_update(&c, 0) && !zero_output());
    }
    /* 原跟随档只替换自转行为：世界系变速小陀螺按2 s周期在3.6～7.2 rad/s间变化。 */
    actChassis = CHASSIS_FOLLOW_UNLIMITED; imu_data.yaw_rate = 10.0f;
    float min_spin = CHASSIS_MAX_ANGULAR_RAD_S, max_spin = 0.0f;
    for (unsigned i = 0; i < 1000; i++)
    {
        chassis_port_feedback(0, false, &f);
        assert(resolve_target(actChassis, &c, &f, &target) == CHASSIS_BEHAVIOR_SPIN_VARIABLE);
        assert(fabsf(target.vx - c.stick_x * CHASSIS_MAX_TRANSLATION_MPS) < 1e-5f);
        assert(target.vy == 0.0f && target.wz > 0.0f);
        min_spin = fminf(min_spin, target.wz); max_spin = fmaxf(max_spin, target.wz);
    }
    assert(fabsf(min_spin - 0.3f * CHASSIS_MAX_ANGULAR_RAD_S) < 0.02f);
    assert(fabsf(max_spin - 0.6f * CHASSIS_MAX_ANGULAR_RAD_S) < 0.02f);
    imu_data.yaw_rate = 0.0f;
    /* 本地 IMU 过期但世界航向仍新鲜：AUTO 照常运行（不因本地 IMU 异常拉停），遥控世界系停止。 */
    clock_tick = 100; world_heading_data.tick = 50;
    for (unsigned i = 0; i < sizeof(modes) / sizeof(modes[0]); i++)
    {
        actChassis = modes[i]; chassis_port_feedback(100, actChassis == CHASSIS_AUTO, &f);
        assert(!f.imu_valid); resolve_target(actChassis, &c, &f, &target);
        bool stopped = actChassis == CHASSIS_FOLLOW_UNLIMITED || actChassis == CHASSIS_SPIN
            || actChassis == CHASSIS_SPIN_UNLIMITED;
        assert(stopped ? target.vx == 0 && target.wz == 0 : target.vx > 0);
        for (unsigned j = 0; j < 4; j++) motor_state[j].feedback_tick = 100;
        assert(chassis_update(&c, 100)); assert(zero_output() == stopped);
    }
    /* 世界航向也过期（100 ms）后，AUTO 安全停止。 */
    clock_tick = 150; actChassis = CHASSIS_AUTO;
    for (unsigned j = 0; j < 4; j++) motor_state[j].feedback_tick = 150;
    assert(chassis_update(&c, 150) && zero_output());
    /* 刚恢复的IMU但未完成世界系对齐：AUTO保持停止，重新对齐即恢复。 */
    refresh_sources(101); actChassis = CHASSIS_AUTO; world_heading_data.aligned = false;
    assert(chassis_update(&c, 101) && zero_output());
    world_heading_data.aligned = true; assert(chassis_update(&c, 101) && !zero_output());
    c.nav_online = false; assert(chassis_update(&c, 101) && zero_output()); c.nav_online = true;
    /* 内部异常目标、单轮离线、锁失败和显式STOP均走真实安全提交门。 */
    c.nav_vx = NAN; assert(chassis_update(&c, 101) && zero_output()); c.nav_vx = 1;
    motor_state[2].has_feedback = false; assert(chassis_update(&c, 101) && zero_output());
    motor_state[2].has_feedback = true; lock_result = -1;
    assert(chassis_update(&c, 101) && zero_output()); lock_result = 0;
    actChassis = CHASSIS_STOP; assert(chassis_update(&c, 101) && zero_output());
    actChassis = CHASSIS_FREE; send_ok = false; assert(!chassis_update(&c, 101)); send_ok = true;
    assert(chassis_update(&c, 101) && !zero_output());
    /* 实际任务连续运行：有效命令后NaN/Inf不喂NAV、不覆盖旧有效命令，200ms失效、202ms恢复。 */
    task_scenario = 1; actChassis = CHASSIS_AUTO; refresh_sources(0);
    if (!setjmp(task_exit)) Chassis_Task(NULL);
    assert(nav_feeds == 2 && world_online && !critical_depth);
    /* 真实初始化依赖：总线未就绪时阻塞重试，不进入控制提交。 */
    task_scenario = 2; port_ready = false; actChassis = CHASSIS_STOP; refresh_sources(300);
    if (!setjmp(task_exit)) Chassis_Task(NULL);
    assert(delay_calls == 1 && zero_output() && !critical_depth && send_calls);
    /* 任务装配失联输入覆盖 HOLD，整个过程不改变拨杆模式，恢复即退出。 */
    task_scenario = 3; actChassis = CHASSIS_FREE; refresh_sources(500);
    rc_data.rc.ch3 = RC_STICK_OFFSET + 330; remote_lost = false;
    if (!setjmp(task_exit)) Chassis_Task(NULL);
    assert(actChassis == CHASSIS_FREE && !remote_lost && !hold_active && !critical_depth);
    puts("底盘行为: 失联覆盖 HOLD、模式保持、固定位置与重连恢复通过");
    puts("底盘整链: 真实任务/反馈/控制/PID/QCP、模式选择、IMU过期与恢复、无效导航不刷新、NAV过期停止、初始化重试和输出门控通过");
    puts("范围: CAN/功率设备接口为桩；运动反馈下 STOP 零输出另由驻车回归覆盖，不证明电机实际收到零指令");
}
'''
if __name__ == '__main__':
    with tempfile.TemporaryDirectory(prefix='sentry-chassis-regression-') as directory:
        directory = Path(directory)
        source = directory / 'chassis.c'
        (directory / 'cmsis_os2.h').write_text('/* 主机 RTOS 桩由测试源提供。 */\n')
        source.write_text(support + controller + functions + tests)
        binary = directory / 'chassis'
        includes = ['user/control/chassis', 'user/control/heading', 'user/control/watchdog',
                    'user/algorithm/pid', 'user/algorithm/qcp']
        subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                        '-fsanitize=address,undefined', '-fno-pie', '-no-pie',
                        '-I' + str(directory), *['-I' + str(ROOT / path) for path in includes], str(source),
                        str(ROOT / 'user/algorithm/pid/pid.c'),
                        str(ROOT / 'user/algorithm/qcp/qcp_solver.c'), '-lm', '-o', str(binary)], check=True)
        subprocess.run([str(binary)], check=True)
