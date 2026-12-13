#!/usr/bin/env python3
"""真实 HOLD/STOP、反馈快照、PID 与功率保护回归；不模拟物理总线或机械响应。"""
from pathlib import Path
import runpy
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
base = runpy.run_path(str(Path(__file__).with_name('chassis_regression.py')))
support = base['support'].replace(
    'static bool judge_is_fresh', 'static bool referee_fresh;\nstatic bool judge_is_fresh'
).replace(
    '{ (void)data; (void)id; (void)tick; return false; }',
    '{ (void)data; (void)id; (void)tick; return referee_fresh; }'
)
start = support.index('void chassis_power_init(float period)')
end = support.index('static struct { struct { int16_t ch1, ch2, ch3; } rc; } rc_data;', start)
support = support[:start] + support[end:]
source = support + base['controller'] + base['functions']
source += '\n#include "chassis_power.c"\n'
source += base['tests'].replace('int main(void)', 'static void regression_main(void)')
source += r'''
static void setup_hold(chassis_command_t *command)
{
    assert(chassis_init(0.002f));
    actChassis = CHASSIS_FREE;
    command->remote_lost = true;
    refresh_sources(500);
    for (unsigned i = 0; i < 4; i++)
    {
        motor_state[i].has_feedback = true;
        motor_state[i].raw.Angle = 10000 + (int32_t)i * 1000;
        motor_state[i].raw.MchanicalAngle = 0;
        motor_state[i].raw.Speed = 0;
        motor_state[i].raw.TorqueCurrent = 0;
        motor_state[i].raw.temp = 30;
        motor_directions[i] = 1;
    }
}
static void assert_reset(void)
{
    assert(!hold_active && isnan(vx_pid.last_error) && isnan(vy_pid.last_error)
        && isnan(wz_pid.last_error) && isnan(follow_pid.last_error));
    for (unsigned i = 0; i < 4; i++)
        assert(isnan(wheel_pid[i].last_error) && wheel_pid[i].integral == 0);
}
int main(void)
{
    chassis_command_t c = {.stick_x = 1, .nav_online = true, .nav_vx = 1,
        .nav_behavior = CHASSIS_BEHAVIOR_HOLD};
    setup_hold(&c);
    assert(chassis_update(&c, clock_tick) && zero_output() && hold_active);
    const chassis_mode_t modes[] = {CHASSIS_FREE, CHASSIS_AUTO, CHASSIS_SPIN,
        CHASSIS_FREE_UNLIMITED, CHASSIS_FOLLOW_UNLIMITED, CHASSIS_SPIN_UNLIMITED};
    for (unsigned i = 0; i < sizeof(modes) / sizeof(modes[0]); i++)
    {
        actChassis = modes[i];
        assert(chassis_update(&c, clock_tick) && zero_output() && hold_active && actChassis == modes[i]);
    }
    const int32_t origin = hold_position[0];
    motor_state[0].raw.Angle += 1000;
    assert(chassis_update(&c, clock_tick) && sent_output[0] < 0 && hold_position[0] == origin);
    const float restoring = sent_output[0];
    for (unsigned n = 0; n < 20; n++)
        assert(chassis_update(&c, clock_tick) && sent_output[0] == restoring && hold_position[0] == origin);
    motor_state[0].raw.Angle = origin;
    assert(chassis_update(&c, clock_tick) && zero_output());
    motor_state[0].raw.Angle = origin - 1000;
    assert(chassis_update(&c, clock_tick) && sent_output[0] > 0);
    /* HOLD 不依赖 IMU，AUTO 的 HOLD 也不依赖世界系对齐。 */
    imu_data.valid = false; world_heading_data.aligned = false;
    actChassis = CHASSIS_AUTO;
    assert(chassis_update(&c, clock_tick) && sent_output[0] > 0);
    c.remote_lost = false;
    c.nav_behavior = CHASSIS_BEHAVIOR_STOP;
    motor_state[0].raw.Speed = 3000;
    assert(chassis_update(&c, clock_tick) && zero_output()); assert_reset();
    c.nav_behavior = CHASSIS_BEHAVIOR_TRANSLATE;
    assert(chassis_update(&c, clock_tick) && zero_output()); assert_reset();
    imu_data.valid = true; world_heading_data.aligned = true;
    assert(chassis_update(&c, clock_tick) && !zero_output());
    c.nav_online = false;
    assert(chassis_update(&c, clock_tick) && zero_output()); assert_reset();
    actChassis = CHASSIS_STOP;
    c.remote_lost = true;
    assert(chassis_update(&c, clock_tick) && zero_output()); assert_reset();
    puts("STOP: 运动反馈下显式行为、导航失联、航向失效、原停止模式均零输出并清 PID，通过");

    setup_hold(&c);
    assert(chassis_update(&c, clock_tick));
    motor_state[0].raw.Angle += 500;
    motor_state[1].has_feedback = false;
    assert(chassis_update(&c, clock_tick) && zero_output()); assert_reset();
    motor_state[1].has_feedback = true;
    assert(chassis_update(&c, clock_tick) && zero_output() && hold_position[0] == motor_state[0].raw.Angle);
    motor_state[0].raw.MchanicalAngle = 8192;
    assert(chassis_update(&c, clock_tick) && zero_output()); assert_reset();
    motor_state[0].raw.MchanicalAngle = 8191;
    assert(chassis_update(&c, clock_tick) && zero_output());
    motor_state[0].raw.Angle += 500;
    send_ok = false;
    assert(!chassis_update(&c, clock_tick)); assert_reset(); send_ok = true;
    assert(chassis_update(&c, clock_tick) && zero_output());
    c.remote_lost = false;
    assert(actChassis == CHASSIS_FREE && chassis_update(&c, clock_tick) && !zero_output() && !hold_active);
    c.remote_lost = true;
    assert(actChassis == CHASSIS_FREE && chassis_update(&c, clock_tick) && zero_output());
    clock_tick += CHASSIS_MOTOR_FEEDBACK_TIMEOUT_MS + 1;
    assert(chassis_update(&c, clock_tick) && zero_output()); assert_reset();
    puts("HOLD: 固定一次位置、双向恢复力矩、退出重入、单轮离线/超时与发送失败清目标，通过");

    /* 累计圈数 int16_t 的正反回绕，以及电机方向归一化。 */
    setup_hold(&c); motor_state[0].raw.Angle = 268435450;
    assert(chassis_update(&c, clock_tick));
    motor_state[0].raw.Angle = -268435450;
    assert(chassis_update(&c, clock_tick) && sent_output[0] < 0);
    setup_hold(&c); motor_state[0].raw.Angle = -268435450;
    assert(chassis_update(&c, clock_tick));
    motor_state[0].raw.Angle = 268435450;
    assert(chassis_update(&c, clock_tick) && sent_output[0] > 0);
    setup_hold(&c); motor_directions[0] = -1;
    assert(chassis_update(&c, clock_tick));
    motor_state[0].raw.Angle += 1000;
    assert(chassis_update(&c, clock_tick) && sent_output[0] > 0);
    puts("HOLD: 编码器累计计数正反回绕及安装方向归一化，通过");

    setup_hold(&c); assert(chassis_update(&c, clock_tick));
    motor_state[0].raw.Angle += 100000;
    assert(chassis_update(&c, clock_tick));
    const float speed_limited = fabsf(sent_output[0]);
    motor_state[0].raw.Angle += 100000;
    assert(chassis_update(&c, clock_tick) && fabsf(sent_output[0]) == speed_limited);
    for (unsigned i = 0; i < 4; i++) motor_state[i].raw.Speed = 10000;
    assert(chassis_update(&c, clock_tick));
    float predicted = CHASSIS_POWER_NO_LOAD_W;
    for (unsigned i = 0; i < 4; i++)
    {
        const float torque = sent_output[i] / CHASSIS_MOTOR_RAW_PER_NM;
        const float speed = 10000 * 3.14159265f / (30 * CHASSIS_MOTOR_REDUCTION_RATIO);
        predicted += CHASSIS_POWER_K1 * torque * torque + torque * speed + CHASSIS_POWER_K2 * speed * speed;
        assert(fabsf(torque) <= CHASSIS_FRICTION_COEFFICIENT * CHASSIS_MASS_KG * CHASSIS_GRAVITY_MPS2
            * CHASSIS_WHEEL_RADIUS_M / 4 + 1e-5f);
        assert(fabsf(sent_output[i]) <= CHASSIS_MOTOR_OUTPUT_LIMIT);
    }
    assert(predicted <= CHASSIS_POWER_OFFLINE_LIMIT_W + 0.01f);
    motor_state[0].raw.temp = (uint8_t)CHASSIS_MOTOR_TEMP_CUTOFF_C;
    assert(chassis_update(&c, clock_tick) && zero_output());
    puts("HOLD: 位置环轮速限幅、摩擦/电流/温度保护与真实功率模型约束，通过");
    setup_hold(&c); assert(chassis_update(&c, clock_tick));
    referee_fresh = true;
    judge_data.robot_status.chassis_power_limit = 0;
    judge_data.power_heat.buffer_energy = 0;
    for (unsigned i = 0; i < 4; i++)
    {
        motor_state[i].raw.Speed = 15000;
        motor_state[i].raw.temp = (uint8_t)CHASSIS_MOTOR_TEMP_CUTOFF_C - 1;
    }
    /* 温度降额后制动力矩过小，模型可行解仅存在于放大输出的一侧，禁止误用 s=1。 */
    assert(chassis_update(&c, clock_tick) && zero_output());
    puts("HOLD: 零功率预算且 0～1 内无可行缩放时零输出，通过");
    /* 引用基础用例，避免其桩被编译器判为未使用；基础整链另由原脚本运行。 */
    (void)regression_main;
    puts("边界: CAN 提交为桩，位置反馈由注入提供；真实驻车、滑移、发热与实时性未验证");
}
'''
with tempfile.TemporaryDirectory(prefix='sentry-chassis-hold-') as directory:
    directory = Path(directory)
    path = directory / 'hold.c'
    (directory / 'cmsis_os2.h').write_text('/* 主机 RTOS 桩由测试源提供。 */\n')
    path.write_text(source)
    binary = directory / 'hold'
    includes = ['user/control/chassis', 'user/control/heading', 'user/control/watchdog',
                'user/algorithm/pid', 'user/algorithm/qcp']
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                    '-fsanitize=address,undefined', '-fno-pie', '-no-pie',
                    '-I' + str(directory), *['-I' + str(ROOT / item) for item in includes], str(path),
                    str(ROOT / 'user/algorithm/pid/pid.c'),
                    str(ROOT / 'user/algorithm/qcp/qcp_solver.c'), '-lm', '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
