#!/usr/bin/env python3
"""超电真实状态发布 -> 底盘反馈 -> 功率积分及裁判指令信息链回归；不模拟物理总线。"""
from pathlib import Path
import runpy
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
base = runpy.run_path(str(Path(__file__).with_name("chassis_regression.py")))
support = base["support"].replace(
    "typedef struct { bool online, error, output_on; float chassis_power_w; uint8_t cap_energy; } supercap_data_t;\n"
    "static void supercap_get_data(supercap_data_t *out) { memset(out, 0, sizeof(*out)); }",
    '#include "super_capacitor.h"',
)
support = support.replace(
    "{ (void)data; (void)id; (void)tick; return false; }",
    "{ (void)data; (void)id; (void)tick; return referee_fresh; }",
).replace("static bool judge_is_fresh", "static bool referee_fresh;\nstatic bool judge_is_fresh")
support = support.replace(
    "void chassis_port_supercap(uint16_t power, uint16_t energy, bool online, bool enable)\n"
    "{ (void)power; (void)energy; (void)online; (void)enable; }",
    "static uint16_t cap_power, cap_buffer;\nstatic bool cap_online, cap_enable;\n"
    "void chassis_port_supercap(uint16_t power, uint16_t energy, bool online, bool enable)\n"
    "{ cap_power = power; cap_buffer = energy; cap_online = online; cap_enable = enable; }",
)
source = support + '\n#include "super_capacitor.c"\n' + base["controller"] + base["functions"]
source += base["tests"].replace("int main(void)", "static void regression_main(void)")
source += r'''
void cap_power_reset(void);
#define chassis_power_init cap_power_init
#define chassis_power_reset cap_power_reset
#define chassis_power_limit cap_power_limit
#define chassis_power_protect cap_power_protect
#include "chassis_power.c"
#undef chassis_power_init
#undef chassis_power_reset
#undef chassis_power_limit
#undef chassis_power_protect
static void test_cap_chain(void)
{
    /* 0xC0: AB 输出已开启 + 新版反馈 + 无错误，额定满电 250。 */
    uint8_t bytes[8] = {0xC0, 0x20, 0x54, 0x00, 0x50, 0x96, 0, 250};
    chassis_feedback_t feedback;
    chassis_command_t command = {.stick_x = 1.0f};
    refresh_sources(1000);
    supercap_update_status(bytes);
    referee_fresh = true;
    judge_data.robot_status.chassis_power_limit = 100;
    judge_data.power_heat.buffer_energy = 30;
    chassis_port_feedback(clock_tick, false, &feedback);
    assert(feedback.referee_online && feedback.supercap_online && feedback.supercap_allow && feedback.supercap_enabled);
    assert(feedback.chassis_power_w == 80.5f && feedback.cap_energy == 250);
    supercap_data_t cap; supercap_get_data(&cap);
    assert(cap.online && !cap.error && cap.output_on && cap.referee_power_w == 64 && cap.chassis_limit_w == 150);
    /* 两路功率不混用，保持原 boost 和不限功率策略。 */
    cap_power_init(0.002f);
    assert(cap_power_limit(false, true, &feedback) == 150.0f);
    assert(cap_power_limit(true, false, &feedback) == 480.0f);
    /* 0x40: 新版反馈 + 无错误 + AB 未开启 -> 允许请求开启 DCDC，但不提前允许 boost。 */
    bytes[0] = 0x40;
    supercap_update_status(bytes);
    chassis_port_feedback(clock_tick, false, &feedback);
    assert(feedback.supercap_online && feedback.supercap_allow && !feedback.supercap_enabled);
    cap_power_reset();
    assert(cap_power_limit(false, true, &feedback) == 100.0f);
    assert(chassis_init(0.002f)); actChassis = CHASSIS_FREE;
    cap_send_cycle = cap_send_period - 1;
    assert(chassis_update(&command, clock_tick));
    assert(cap_online && cap_enable);
    /* AB 开启后（0xC0，含 WPT/limitFactor 高位 0xFC 均无错）放开 boost。 */
    bytes[0] = 0xFC;
    supercap_update_status(bytes);
    chassis_port_feedback(clock_tick, false, &feedback);
    assert(feedback.supercap_online && feedback.supercap_allow && feedback.supercap_enabled);
    cap_power_reset();
    assert(cap_power_limit(false, true, &feedback) == 150.0f);
    supercap_get_data(&cap); assert(cap.online && !cap.error && cap.output_on && cap.referee_power_w == 64);
    /* 同一裁判链路动态改变上限：不硬编码100 W，发送仍只转发基础上限。 */
    const uint16_t limits[] = {150, 120, 50};
    for (unsigned i = 0; i < sizeof(limits) / sizeof(limits[0]); i++)
    {
        judge_data.robot_status.chassis_power_limit = limits[i];
        chassis_port_feedback(clock_tick, false, &feedback);
        assert(feedback.referee_online && feedback.power_limit_w == limits[i]);
        feedback.chassis_power_w = 0.0f;
        cap_power_reset(); assert(cap_power_limit(false, false, &feedback) == limits[i]);
        cap_power_reset(); assert(cap_power_limit(false, true, &feedback) == limits[i] + 50.0f);
        cap_send_cycle = cap_send_period - 1;
        assert(chassis_update(&command, clock_tick));
        assert(cap_power == limits[i] && cap_buffer == 30 && cap_online && cap_enable);
    }
    judge_data.robot_status.chassis_power_limit = 100;
    judge_data.power_heat.buffer_energy = 45;
    chassis_port_feedback(clock_tick, false, &feedback);
    feedback.chassis_power_w = 0.0f;
    feedback.cap_energy = 0;
    cap_power_reset(); assert(cap_power_limit(false, true, &feedback) == 100.0f);
    feedback.cap_energy = 9;
    cap_power_reset(); assert(cap_power_limit(false, true, &feedback) == 100.0f);
    feedback.cap_energy = 129;
    cap_power_reset(); assert(fabsf(cap_power_limit(false, true, &feedback) - (100.0f + 50.0f * 120.0f / 241.0f)) < 1e-4f);
    feedback.cap_energy = 250;
    cap_power_reset(); assert(cap_power_limit(false, true, &feedback) == 150.0f);
    feedback.cap_energy = 255;
    cap_power_reset(); assert(cap_power_limit(false, true, &feedback) == 150.0f);
    feedback.buffer_energy_j = 15.0f;
    cap_power_reset(); assert(cap_power_limit(false, true, &feedback) == 75.0f);
    feedback.buffer_energy_j = 0.0f;
    cap_power_reset(); assert(cap_power_limit(false, true, &feedback) == 0.0f);
    puts("功率预算: 移除固定15W、150/120/50W实时裁判上限与发送、0/9/129/250/255电量(满电250)的0~50W boost、缓冲降额通过");
    /* 真实 chassis_update 的 30 ms 分频调用把裁判 W/J 和电容状态传入发送边界。 */
    assert(chassis_init(0.002f)); actChassis = CHASSIS_FREE;
    cap_send_cycle = cap_send_period - 1;
    assert(chassis_update(&command, clock_tick));
    assert(cap_power == 100 && cap_buffer == 45 && cap_online && cap_enable);
    referee_fresh = false;
    cap_send_cycle = cap_send_period - 1;
    assert(chassis_update(&command, clock_tick));
    assert(cap_power == (uint16_t)CHASSIS_POWER_OFFLINE_LIMIT_W && cap_buffer == CHASSIS_SUPERCAP_OFFLINE_BUFFER_J && cap_enable);
    referee_fresh = true;
    judge_data.power_heat.buffer_energy = 45;
    cap_send_cycle = cap_send_period - 1;
    assert(chassis_update(&command, clock_tick));
    assert(cap_power == 100 && cap_buffer == 45 && cap_enable);
    /* 不限功率模式（s2=1）无论裁判在线与否一律发 CHASSIS_SUPPLY_POWER_LIMIT_W（480 W），保持允许充电。 */
    actChassis = CHASSIS_FREE_UNLIMITED;
    cap_send_cycle = cap_send_period - 1;
    assert(chassis_update(&command, clock_tick));
    assert(cap_power == (uint16_t)CHASSIS_SUPPLY_POWER_LIMIT_W && cap_buffer == 45 && cap_enable);
    referee_fresh = false;
    actChassis = CHASSIS_SPIN_UNLIMITED;
    cap_send_cycle = cap_send_period - 1;
    assert(chassis_update(&command, clock_tick));
    assert(cap_power == (uint16_t)CHASSIS_SUPPLY_POWER_LIMIT_W && cap_buffer == CHASSIS_SUPERCAP_OFFLINE_BUFFER_J && cap_enable);
    referee_fresh = true;
    actChassis = CHASSIS_FREE;
    cap_send_cycle = cap_send_period - 1;
    assert(chassis_update(&command, clock_tick));
    assert(cap_power == 100 && cap_buffer == 45 && cap_enable);
    /* 板端错误等级非零（低2位）：即使 AB 仍为 1（0xC2）也禁止请求开启和 boost，保留正常测量。 */
    bytes[0] = 0xC2; supercap_update_status(bytes);
    chassis_port_feedback(clock_tick, false, &feedback);
    assert(feedback.supercap_online && !feedback.supercap_allow && !feedback.supercap_enabled);
    cap_power_reset(); assert(cap_power_limit(false, true, &feedback) == 100.0f);
    cap_send_cycle = cap_send_period - 1;
    assert(chassis_update(&command, clock_tick));
    assert(cap_online && !cap_enable);
    /* 过期后电机模型接管；下一有效帧自动恢复，不锁存或请求重启。 */
    refresh_sources(1101); chassis_port_feedback(clock_tick, false, &feedback);
    assert(!feedback.supercap_online && !feedback.supercap_allow && !feedback.supercap_enabled);
    feedback.chassis_power_w = 1000000.0f;
    cap_power_reset(); assert(cap_power_limit(false, true, &feedback) == 100.0f);
    bytes[0] = 0xC0; supercap_update_status(bytes);
    chassis_port_feedback(clock_tick, false, &feedback);
    assert(feedback.supercap_online && feedback.supercap_allow && feedback.supercap_enabled);
    assert(critical_depth == 0);
    puts("超电信息链: 0x052状态位分离(请求vs助力)、250满电标定、裁判W/J优先、离线30J缓冲、错误/过期降级和恢复通过");
}
int main(void)
{
    regression_main(); test_cap_chain(); return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="sentry-supercap-") as tmp:
    directory = Path(tmp)
    (directory / "cmsis_os2.h").write_text("")
    (directory / "FreeRTOS.h").write_text("typedef unsigned UBaseType_t;\n")
    (directory / "task.h").write_text(
        "#define taskENTER_CRITICAL_FROM_ISR() (critical_depth++)\n"
        "#define taskEXIT_CRITICAL_FROM_ISR(saved) do { assert(critical_depth == (saved) + 1); critical_depth = (saved); } while (0)\n"
    )
    (directory / "test.c").write_text(source)
    includes = [directory] + [ROOT / path for path in (
        "user/control/chassis", "user/control/heading", "user/control/watchdog",
        "user/algorithm/pid", "user/algorithm/qcp", "user/module/supercapacitor",
    )]
    command = ["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
               "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-fno-pie", "-no-pie"]
    command += [arg for path in includes for arg in ("-I", str(path))]
    command += [str(directory / "test.c"), str(ROOT / "user/algorithm/pid/pid.c"),
                str(ROOT / "user/algorithm/qcp/qcp_solver.c"), "-lm", "-o", str(directory / "test")]
    subprocess.run(command, check=True)
    subprocess.run([str(directory / "test")], check=True)
