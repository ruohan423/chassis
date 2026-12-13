#!/usr/bin/env python3
"""无裁判、无超电的真实遥控/任务/功率/控制回归；机械模型及 CAN 提交为桩。"""
from pathlib import Path
import runpy
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
base = runpy.run_path(str(Path(__file__).with_name('chassis_regression.py')))
extract = base['extract']
support = base['support'].replace(
    'static struct { struct { int16_t ch1, ch2, ch3; } rc; } rc_data;',
    '#include "remote.h"')
power_stubs = '''void chassis_power_init(float period) { assert(fabsf(period - 0.002f) < 1e-6f); }
void chassis_power_reset(void) {}
float chassis_power_limit(bool unlimited, bool boost, const chassis_feedback_t *f)
{ (void)unlimited; (void)boost; (void)f; return 1000; }
void chassis_power_protect(float output[4], const chassis_feedback_t *f) { (void)output; (void)f; }
'''
assert power_stubs in support
support = support.replace(power_stubs, '').replace(', delay_calls;', ';')
send_stub = '''bool chassis_port_send(const float output[4])
{ for (unsigned i = 0; i < 4; i++) assert(isfinite(output[i]));
memcpy(sent_output, output, sizeof(sent_output)); send_calls++; return send_ok; }
'''
assert send_stub in support
support = support.replace(send_stub, '')
support = support.replace('static float motor_directions[4] = {1, 1, 1, 1};', '''
static const uint8_t motor_ids[4] = {CHASSIS_LF_MOTOR_ID, CHASSIS_LB_MOTOR_ID,
    CHASSIS_RB_MOTOR_ID, CHASSIS_RF_MOTOR_ID};
static const float motor_directions[4] = {CHASSIS_LF_MOTOR_DIRECTION, CHASSIS_LB_MOTOR_DIRECTION,
    CHASSIS_RB_MOTOR_DIRECTION, CHASSIS_RF_MOTOR_DIRECTION};''')
support = support.replace('static struct { struct { int16_t TorqueCurrent, Speed; uint8_t temp; int32_t Angle; uint16_t MchanicalAngle; } raw;',
                          '#include "motor.h"\nstatic struct { RM3508_TypeDef raw;')
support += r'''
#define USER_CAN_DATA_LENGTH 8U
#define HAL_OK 0
#define HAL_ERROR 1
typedef struct { unsigned instance; } CAN_HandleTypeDef;
static CAN_HandleTypeDef hcan1 = {1};
typedef struct { unsigned id, length; bool extended; uint8_t data[8]; } user_can_frame_t;
typedef unsigned UBaseType_t;
static UBaseType_t taskENTER_CRITICAL_FROM_ISR(void) { critical_depth++; return 0; }
static void taskEXIT_CRITICAL_FROM_ISR(UBaseType_t mask) { assert(!mask && critical_depth); critical_depth--; }
static int user_can_send(CAN_HandleTypeDef *can, uint32_t id, const uint8_t *frame, uint32_t length)
{
    assert(can == &hcan1 && id == 0x200 && length == 8);
    for (unsigned i = 0; i < 4; i++)
    {
        unsigned slot = motor_ids[i] - 1;
        int16_t raw = (int16_t)((uint16_t)frame[2 * slot] << 8 | frame[2 * slot + 1]);
        sent_output[i] = raw * motor_directions[i];
    }
    send_calls++;
    return send_ok ? HAL_OK : HAL_ERROR;
}
static bool stop_latched;
static unsigned reset_calls;
static void __set_FAULTMASK(unsigned mask) { assert(mask == 1); }
static void HAL_NVIC_SystemReset(void) { reset_calls++; }
static void on_remote(const Remote *rc);
static void on_mouse_key(const Mouse *mouse, Key_t key, Key_t lastkey);
static void on_stop(void);
'''
functions = base['functions']
functions += extract('user/control/chassis/chassis_port.c',
                     'bool chassis_port_send(const float output[CHASSIS_MOTOR_COUNT])')
functions += extract('user/module/motor/motor.c',
                     'static int16_t motor_angle_difference(uint16_t angle, uint16_t last_angle)')
functions += extract('user/module/motor/motor.c', 'void RM3508_Receive(RM3508_TypeDef *Dst, const uint8_t *Data)')
functions += extract('user/control/chassis/chassis_port.c',
                     'static void on_can_frame(CAN_HandleTypeDef *can_handle, const user_can_frame_t *frame)')
functions += ''.join(extract('user/task/remote_task/remote_task.c', signature) for signature in [
    'static void on_remote(const Remote *rc)',
    'static void on_mouse_key(const Mouse *mouse, Key_t key, Key_t lastkey)',
    'static void on_stop(void)',
])
functions += '#include "' + str(ROOT / 'user/control/chassis/chassis_power.c') + '"\n'
tests = r'''
static float body_vx, body_vy, body_wz, body_x, body_y, body_yaw;
static float max_side, max_spin, peak_raw;
static bool dynamic_model, free_sequence, spin_sequence;
static unsigned steps, elapsed, sequence_s2;
static uint8_t dbus[18];

/* 按协议独立编码四个 11 位通道；拨杆占第 5 字节高四位。 */
static void remote_frame(unsigned s1, unsigned s2, int x, int y, int w)
{
    const unsigned channels[4] = {1024U, 1024U + w, 1024U - y, 1024U + x};
    memset(dbus, 0, sizeof(dbus));
    for (unsigned ch = 0; ch < 4; ch++)
        for (unsigned bit = 0; bit < 11; bit++)
            dbus[(ch * 11 + bit) / 8] |= ((channels[ch] >> bit) & 1U) << ((ch * 11 + bit) % 8);
    dbus[5] |= (s1 << 6) | (s2 << 4);
    assert(remote_frame_valid(dbus));
    remote_rx(dbus);
    assert(rc_data.rc.ch3 == 1024 + x && rc_data.rc.ch2 == 1024 - y && rc_data.rc.ch1 == 1024 + w);
}

static void refresh_sources(uint32_t tick)
{
    clock_tick = tick;
    imu_data.tick = tick;
    imu_data.valid = true;
    imu_data.yaw_rad = body_yaw;
    imu_data.yaw_rate = body_wz;
    for (unsigned i = 0; i < 4; i++) motor_state[i].feedback_tick = tick;
}

/* 理想无侧滑刚体：由轮侧力矩投影求整车加速度，不模拟轮胎、电池和 CAN 时序。 */
static void integrate_body(void)
{
    const float t0 = sent_output[0] / CHASSIS_MOTOR_RAW_PER_NM;
    const float t1 = sent_output[1] / CHASSIS_MOTOR_RAW_PER_NM;
    const float t2 = sent_output[2] / CHASSIS_MOTOR_RAW_PER_NM;
    const float t3 = sent_output[3] / CHASSIS_MOTOR_RAW_PER_NM;
    const float force_x = (t0 + t1 - t2 - t3) / (sqrtf(2) * CHASSIS_WHEEL_RADIUS_M);
    const float force_y = (-t0 + t1 + t2 - t3) / (sqrtf(2) * CHASSIS_WHEEL_RADIUS_M);
    const float torque_z = -(t0 + t1 + t2 + t3) * SPIN_LEVER / (sqrtf(2) * CHASSIS_WHEEL_RADIUS_M);
    body_vx += 0.002f * (force_x - body_vx) / CHASSIS_MASS_KG;
    body_vy += 0.002f * (force_y - body_vy) / CHASSIS_MASS_KG;
    body_wz += 0.002f * (torque_z - 0.2f * body_wz) / CHASSIS_INERTIA_KGM2;
    body_yaw += body_wz * 0.002f;
    body_x += (cosf(body_yaw) * body_vx - sinf(body_yaw) * body_vy) * 0.002f;
    body_y += (sinf(body_yaw) * body_vx + cosf(body_yaw) * body_vy) * 0.002f;
    max_side = fmaxf(max_side, fabsf(body_vy));
    max_spin = fmaxf(max_spin, fabsf(body_wz));
    const float sign_x[4] = {-1, -1, 1, 1};
    const float sign_y[4] = {1, -1, -1, 1};
    for (unsigned i = 0; i < 4; i++)
    {
        const float speed = -(sign_x[i] * body_vx + sign_y[i] * body_vy + SPIN_LEVER * body_wz)
            / (sqrtf(2) * CHASSIS_WHEEL_RADIUS_M);
        const uint16_t rpm = (uint16_t)(int16_t)lroundf(speed / (3.141592653589793f / (30 * CHASSIS_MOTOR_REDUCTION_RATIO)));
        const uint16_t current = (uint16_t)(int16_t)sent_output[i];
        user_can_frame_t feedback = {.id = 0x200U + motor_ids[i], .length = 8,
            .data = {0, 0, rpm >> 8, rpm & 255, current >> 8, current & 255, 30, 0}};
        on_can_frame(&hcan1, &feedback);
        peak_raw = fmaxf(peak_raw, fabsf(sent_output[i]));
    }
}

static void osDelayUntil(uint32_t next)
{
    assert(!critical_depth && next == clock_tick + 2);
    assert(!reset_calls);
    for (unsigned i = 0; i < 4; i++) assert(isfinite(sent_output[i]));
    if (dynamic_model) integrate_body();
    refresh_sources(next);
    elapsed++;
    if (free_sequence)
    {
        if (elapsed == 5000)
        {
            printf("理想闭环 s2=%u: vx=%.4f m/s，x=%.3f m，最大|vy|=%.7f，最大|wz|=%.7f，峰值原始电流=%.1f，缓冲=%.3f J\n",
                sequence_s2, body_vx, body_x, max_side, max_spin, peak_raw, virtual_buffer_j);
            assert(body_vx > 1.9f && body_vx < 2.3f && body_x > 15);
            assert(max_side < 1e-4f && max_spin < 1e-4f && fabsf(body_y) < 1e-4f);
            assert(peak_raw <= CHASSIS_MOTOR_OUTPUT_LIMIT);
            remote_frame(1, sequence_s2, 0, 0, 0);
        }
        else if (elapsed == 6500)
        {
            assert(fabsf(body_vx) < 0.02f);
            remote_frame(1, sequence_s2, -660, 0, 0);
        }
        else if (elapsed == 9500)
        {
            assert(body_vx < -1.9f && max_side < 1e-4f && max_spin < 1e-4f);
            remote_frame(1, sequence_s2 == 1 ? 3 : 1, 330, 0, 0);
        }
        else if (elapsed == 12500)
            assert(body_vx > 0.9f && body_vx < 1.2f && max_spin < 1e-4f);
    }
    if (spin_sequence)
    {
        if (elapsed == 5000)
        {
            printf("小陀螺 s2=%u: wz=%.4f rad/s，vx=%.7f，vy=%.7f\n", sequence_s2, body_wz, body_vx, body_vy);
            assert(body_wz > 4.6f && body_wz < 4.9f && fabsf(body_vx) < 1e-4f && fabsf(body_vy) < 1e-4f);
            remote_frame(1, sequence_s2, 0, 0, 0);
        }
        else if (elapsed == 6500) assert(fabsf(body_wz) < 0.02f);
    }
    if (!--steps) longjmp(task_exit, 1);
}
static void osDelay(uint32_t ticks)
{
    (void)ticks;
    assert(!"正常仿真不应进入初始化重试");
}
static void run_task(unsigned count)
{
    steps = count;
    elapsed = 0;
    if (!setjmp(task_exit)) Chassis_Task(NULL);
}
static void clear_body(void)
{
    body_vx = body_vy = body_wz = body_x = body_y = body_yaw = 0;
    max_side = max_spin = peak_raw = 0;
    memset(motor_state, 0, sizeof(motor_state));
    for (unsigned i = 0; i < 4; i++)
    {
        motor_state[i].has_feedback = true;
        motor_state[i].raw.temp = 30;
    }
    refresh_sources(0);
    world_heading_data.aligned = true;
}
static void assert_forward(void)
{
    assert(sent_output[0] > 0 && sent_output[1] > 0 && sent_output[2] < 0 && sent_output[3] < 0);
    assert(fabsf(sent_output[0] - sent_output[1]) < 0.05f);
    assert(fabsf(sent_output[0] + sent_output[2]) < 0.05f);
    assert(fabsf(sent_output[0] + sent_output[3]) < 0.05f);
}
int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    remote_clear();
    Remote_RegisterCallbacks(on_remote, on_mouse_key, on_stop);
    clear_body();
    chassis_feedback_t f;
    chassis_port_feedback(0, false, &f);
    assert(!f.referee_online && !f.supercap_online && !f.supercap_enabled);
    chassis_power_init(0.002f);
    assert(fabsf(chassis_power_limit(false, true, &f) - 100) < 1e-5f);
    assert(fabsf(chassis_power_limit(true, false, &f) - 480) < 1e-5f);

    /* 真实 DBUS -> 模式回调 -> Chassis_Task -> 功率/PID/QCP -> 提交接口。 */
    const unsigned switches[6][2] = {{1,1}, {2,1}, {3,1}, {1,3}, {2,3}, {3,3}};
    const chassis_mode_t modes[6] = {CHASSIS_FREE_UNLIMITED, CHASSIS_FOLLOW_UNLIMITED,
        CHASSIS_SPIN_UNLIMITED, CHASSIS_FREE, CHASSIS_AUTO, CHASSIS_SPIN};
    for (unsigned i = 0; i < 6; i++)
    {
        clear_body();
        remote_frame(switches[i][0], switches[i][1], 330, 0, 0);
        assert(actChassis == modes[i]);
        run_task(1);
        if (i == 0 || i == 1 || i == 3) assert_forward();
        if (i == 4) for (unsigned wheel = 0; wheel < 4; wheel++) assert(sent_output[wheel] == 0);
        printf("模式 s1=%u s2=%u -> %u，四轮原始输出 [%+.1f,%+.1f,%+.1f,%+.1f]\n",
            switches[i][0], switches[i][1], actChassis,
            sent_output[0], sent_output[1], sent_output[2], sent_output[3]);
    }

    /* 两个自由模式，双向、各轴、对角、微小摇杆输入，静止状态无意外自转。 */
    for (unsigned s2 = 1; s2 <= 3; s2 += 2)
    {
        for (int x = -660; x <= 660; x += 11)
        {
            clear_body(); remote_frame(1, s2, x, 0, 0); run_task(1);
            assert(fabsf(sent_output[0] - sent_output[1]) < 0.05f);
            assert(fabsf(sent_output[0] + sent_output[2]) < 0.05f);
            assert(fabsf(sent_output[0] + sent_output[3]) < 0.05f);
            if (x) assert(sent_output[0] * x > 0);
        }
        for (int x = -660; x <= 660; x += 110)
            for (int y = -660; y <= 660; y += 110)
            {
                clear_body(); remote_frame(1, s2, x, y, 0); run_task(1);
                assert(fabsf(sent_output[0] + sent_output[2]) < 0.05f);
                assert(fabsf(sent_output[1] + sent_output[3]) < 0.05f);
            }
    }
    puts("静态扫点: 242 个前后输入与 338 个二维输入通过，未混入自转力矩");

    /* 每种自由模式连续 10 秒，电流与速度反馈回接真实功率估算。 */
    dynamic_model = true;
    for (unsigned s2 = 1; s2 <= 3; s2 += 2)
    {
        clear_body(); remote_frame(1, s2, 660, 0, 0);
        free_sequence = true; sequence_s2 = s2;
        run_task(12500);
        free_sequence = false;
    }
    puts("真实功率闭环: 两种自由模式加速/回中制动/反向/功率模式切换通过");
    for (unsigned s2 = 1; s2 <= 3; s2 += 2)
    {
        clear_body(); remote_frame(3, s2, 0, 0, 0);
        spin_sequence = true; sequence_s2 = s2;
        run_task(6500);
        spin_sequence = false;
    }
    /* 反馈过期全停，下一次有效四轮反馈后直控自动恢复。 */
    dynamic_model = false;
    clear_body(); remote_frame(1, 1, 330, 0, 0); run_task(1); assert_forward();
    motor_state[2].has_feedback = false;
    run_task(1);
    for (unsigned i = 0; i < 4; i++) assert(sent_output[i] == 0);
    motor_state[2].has_feedback = true;
    run_task(1); assert_forward();
    puts("模式/恢复: 小陀螺与自由模式切换、单轮失联全停与恢复通过");
    puts("边界: 理想对称无侧滑模型；实际CAN送达、电机执行、安装轮序、IMU采样与RTOS竞争不由本测试证明");
}
'''
with tempfile.TemporaryDirectory(prefix='sentry-chassis-motion-') as directory:
    directory = Path(directory)
    source = directory / 'motion.c'
    (directory / 'cmsis_os2.h').write_text('/* 主机桩由 motion.c 提供。 */\n')
    (directory / 'main.h').write_text('/* motor.h 的硬件头文件桩。 */\n')
    remote_source = '#include "' + str(ROOT / 'user/module/remote/remote.c') + '"\n'
    source.write_text(support + remote_source + base['controller'] + functions + tests)
    binary = directory / 'motion'
    includes = ['user/control/chassis', 'user/control/heading', 'user/control/watchdog',
                'user/algorithm/pid', 'user/algorithm/qcp', 'user/module/remote', 'user/module/motor']
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                    '-fsanitize=address,undefined', '-fno-pie', '-no-pie',
                    '-I' + str(directory), *['-I' + str(ROOT / path) for path in includes], str(source),
                    str(ROOT / 'user/algorithm/pid/pid.c'),
                    str(ROOT / 'user/algorithm/qcp/qcp_solver.c'), '-lm', '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
