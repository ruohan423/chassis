#!/usr/bin/env python3
"""提取当前实现进行主机回归；不模拟 STM32 的实时性或物理接线。"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def extract(path, signature):
    text = (ROOT / path).read_text()
    start = text.index(signature + "\n{")
    end = text.index("{", start) + 1
    depth = 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end] + "\n"


common = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
static uint32_t clock_tick;
static int32_t lock_result;
static int32_t osKernelLock(void) { return lock_result; }
static int32_t osKernelRestoreLock(int32_t old) { assert(old == 0); return 0; }
static uint32_t osKernelGetTickCount(void) { return clock_tick; }
'''
header = '#include "' + str(ROOT / 'user/control/heading/world_heading.h') + '"\n'
config = '#include "' + str(ROOT / 'user/control/heading/world_heading_config.h') + '"\n'
freshness = extract('user/control/heading/world_heading.c', 'bool imu_is_fresh(uint32_t now_tick)')
heading_support = r'''
#define IMU_HISTORY_CAPACITY (WORLD_HEADING_HISTORY_MS + 4U)
#define CHASSIS_AUTO 1U
static uint32_t actChassis;
imu_data_t imu_data;
world_heading_t world_heading_data;
static struct { uint32_t tick; float yaw_rad; } imu_history[IMU_HISTORY_CAPACITY];
static uint8_t imu_history_head, imu_history_count;
static bool nav_online_state, prev_imu_valid, aligned, static_timing, has_accepted_radar;
static float prev_imu_yaw, yaw_offset_rad;
static uint32_t prev_imu_tick, static_start_tick;
static float angle_wrap(float value) { return remainderf(value, 6.28318530718f); }
static float angle_diff(float a, float b) { return angle_wrap(a - b); }
static void fuse_radar_observation(uint32_t tick, float rate, bool ready)
{ (void)tick; (void)rate; (void)ready; }
'''
heading_tests = r'''
int main(void)
{
    assert(!imu_is_fresh(0));
    world_heading_update(0.0f, 0.1f, 100);
    assert(imu_data.valid && imu_data.tick == 100 && imu_history_count == 1);
    assert(imu_is_fresh(199) && !imu_is_fresh(200));
    /* 异常样本与源停更是独立场景：异常样本立即无效，不等超时。 */
    world_heading_update(2.0f, 0.1f, 101);
    assert(!imu_data.valid && !imu_is_fresh(101) && !world_heading_data.aligned);
    assert(imu_history_count == 0 && imu_data.yaw_rad == 0 && imu_data.yaw_rate == 0);
    /* 保持原有跳变恢复基线：下一拍在新基线附近正常恢复。 */
    world_heading_update(2.01f, 0.1f, 102);
    assert(imu_is_fresh(102) && fabsf(imu_data.yaw_rad - 2.01f) < 1e-6f);
    world_heading_update(NAN, 0.0f, 103);
    assert(!imu_data.valid && imu_history_count == 0);
    world_heading_update(3.13f, 0.0f, 104);
    world_heading_update(-3.13f, 0.0f, 105);
    assert(imu_data.valid); /* 跨 ±π 不误判跳变。 */
    world_heading_update(0.2f, 0.0f, UINT32_MAX - 49U);
    assert(imu_is_fresh(49U) && !imu_is_fresh(50U));
    lock_result = -1;
    world_heading_update(0.3f, 0.0f, 51U);
    assert(imu_data.tick == UINT32_MAX - 49U && !imu_is_fresh(51U));
    clock_tick = 1; assert(osKernelGetTickCount() == 1);
    puts("IMU: 异常拒绝、独立停更、恢复、角度环绕、tick 环绕与发布失败通过");
}
'''

comm_support = r'''
#define HAL_UART_STATE_READY 0U
#define UART_FRAME_SOF 0x5AU
#define UART_STATE_PAYLOAD_SIZE 9U
#define UART_CMD_ID_STATE 0x1001U
#define UART_STATE_FRAME_SIZE 19U
#define UART_FRAME_CRC_SIZE 2U
#define UART_SEND_MIN_INTERVAL_MS 2U
#define UART_STATE_SEND_INTERVAL_MS 10U
#define UART_JUDGE_PACKET_COUNT 16U
#define CAN_COMMUN_GIMBAL_TIMEOUT_MS 20U
#define CAN_COMMUN_IMU_LENGTH 8U
#define CAN_COMMUN_IMU_ID 0x312U
#define CAN_COMMUN_ANGLE_LSB_RAD 0.0001f
#define CAN_COMMUN_BULLET_SPEED_LSB_M_S 0.01f
#define JUDGE_DATA_ROBOT_STATUS 0U
#define JUDGE_DATA_POWER_HEAT 1U
#define JUDGE_DATA_SHOOT 2U
imu_data_t imu_data;
world_heading_t world_heading_data;
static struct { uint32_t tick; bool online, pitch_status; } gimbal_data;
static struct {
    uint32_t valid_mask;
    struct { uint16_t shooter_17mm_barrel_heat; } power_heat;
    struct { uint16_t shooter_barrel_heat_limit; } robot_status;
    struct { float initial_speed; } shoot;
} judge_data;
#define DMA_SxCR_EN 1U
#define USART_CR3_DMAT 2U
#define HAL_OK 0
static struct { unsigned CR; } dma_regs;
static struct { unsigned CR3; } uart_regs;
static struct { __typeof__(dma_regs) *Instance; } tx_dma = { &dma_regs };
static struct {
    unsigned gState;
    __typeof__(tx_dma) *hdmatx;
    __typeof__(uart_regs) *Instance;
} huart1 = { 0, &tx_dma, &uart_regs };
static bool tx_abort_pending;
static unsigned hcan2;
static uint8_t tx_buffer[50], sent_can[8];
static uint32_t state_send_tick;
static bool has_sent_state, has_sent_packet;
static uint32_t last_send_tick, tx_start_tick;
static uint8_t next_judge_packet;
static unsigned uart_sends, can_sends, judge_sends;
static int can_result;
static void taskENTER_CRITICAL(void) {}
static void taskEXIT_CRITICAL(void) {}
static bool judge_is_fresh(const void *data, unsigned id, uint32_t tick)
{ (void)data; (void)id; (void)tick; return true; }
static uint16_t uart_crc16(const uint8_t *data, uint16_t size)
{ (void)data; (void)size; return 0; }
static bool uart_transmit(uint16_t size, uint32_t tick)
{ assert(size == 19 && tick == clock_tick); uart_sends++; return true; }
static bool uart_send_judge(uint32_t tick, uint8_t index)
{ (void)tick; (void)index; judge_sends++; return true; }
static int user_can_send(void *handle, unsigned id, const uint8_t *data, uint8_t size)
{
    assert(handle == &hcan2 && id == 0x312U && size == 8);
    can_sends++; memcpy(sent_can, data, size); return can_result;
}
/* UART 所有权另由 uart_regression.py 覆盖，这里只模拟可提交状态。 */
static bool uart_tx_idle(const void *handle) { (void)handle; return true; }
static int HAL_UART_AbortTransmit(void *handle) { (void)handle; return 0; }
'''
comm_tests = r'''
int main(void)
{
    clock_tick = 100;
    imu_data = (imu_data_t){ .yaw_rad = 0.2f, .yaw_rate = 0.1f, .tick = 100, .valid = true };
    can_send_imu(); uart_send_update(clock_tick);
    assert(can_sends == 1 && uart_sends == 1);
    /* 源停更：valid 保持 true，但独立的新鲜度判定抑制两条姿态发送。 */
    clock_tick = 200;
    can_send_imu(); uart_send_update(clock_tick);
    assert(can_sends == 1 && uart_sends == 1 && judge_sends == 1);
    /* 新到但异常：时间戳新鲜也不能发送。 */
    imu_data.tick = 200; imu_data.valid = false;
    clock_tick = 202;
    can_send_imu(); uart_send_update(clock_tick);
    assert(can_sends == 1 && uart_sends == 1 && judge_sends == 2);
    /* 邮箱忙的旧姿态不排队；恢复后仅用新的姿态。 */
    imu_data.valid = true; imu_data.yaw_rad = 0.3f; imu_data.tick = 202;
    can_result = 1; can_send_imu();
    imu_data.yaw_rad = 0.4f; imu_data.tick = 203; clock_tick = 203;
    can_result = 0; can_send_imu();
    int16_t yaw; memcpy(&yaw, sent_can, sizeof(yaw)); assert(yaw == 4000);
    uart_send_update(clock_tick); assert(uart_sends == 2);
    (void)tx_start_tick; (void)HAL_UART_AbortTransmit; (void)uart_tx_idle;
    puts("通信: 新鲜样本、停更抑制、异常抑制、裁判不饥饿与最新姿态恢复通过");
}
'''
fusion_support = heading_support.replace(
    'static void fuse_radar_observation(uint32_t tick, float rate, bool ready)\n'
    '{ (void)tick; (void)rate; (void)ready; }', r'''
#define CAN_COMMUN_GIMBAL_HISTORY_CAPACITY 48U
#define CAN_COMMUN_GIMBAL_TIMEOUT_MS 20U
#define IMU_HISTORY_MAX_SPAN_MS 20U
static uint32_t last_accepted_tick, last_radar_seq;
typedef struct { uint32_t timestamp; float yaw_rad; uint32_t seq; bool valid; } uart_radar_obs_t;
typedef struct { uint32_t tick; float theta_bg_rad; bool angle_valid; } gimbal_sample_t;
static uart_radar_obs_t radar;
static bool radar_pending;
static gimbal_sample_t gimbal_history_copy[48], external_gimbal[48];
static uint8_t external_count;
static uint32_t external_now;
static bool uart_read_radar(uart_radar_obs_t *out)
{ if (!radar_pending) return false; *out = radar; radar_pending = false; return true; }
static uint8_t can_read_history(gimbal_sample_t *out, uint8_t capacity, uint32_t *now)
{ assert(external_count <= capacity); memcpy(out, external_gimbal, external_count * sizeof(*out));
*now = external_now; return external_count; }
static float angle_interp(float a, float b, float alpha) { return angle_wrap(a + alpha * angle_diff(b, a)); }
static float float_constrain(float value, float low, float high)
{ return value < low ? low : value > high ? high : value; }
static void fuse_radar_observation(uint32_t tick, float rate, bool ready);
static bool interpolate_imu_history(uint32_t tick, float *out);
static bool gimbal_step_ok(const gimbal_sample_t *prev, const gimbal_sample_t *cur);
static bool interpolate_gimbal_history(uint32_t tick, float *out);
''')
fusion_functions = ''.join(extract('user/control/heading/world_heading.c', signature) for signature in [
    'void world_heading_nav(bool nav_online)',
    'void world_heading_update(float raw_yaw_rad, float yaw_rate, uint32_t now_tick)',
    'static void fuse_radar_observation(uint32_t now_tick, float yaw_rate, bool align_ready)',
    'static bool interpolate_imu_history(uint32_t target_tick, float *out_yaw_rad)',
    'static bool gimbal_step_ok(const gimbal_sample_t *prev, const gimbal_sample_t *cur)',
    'static bool interpolate_gimbal_history(uint32_t target_tick, float *out_theta_bg)',
])
fusion_tests = r'''
static void observe(uint32_t tick, float yaw, bool valid)
{ radar = (uart_radar_obs_t){ tick, yaw, radar.seq + 1, valid }; radar_pending = true; }
static void sample(uint32_t tick)
{
    external_count = 1; external_now = tick;
    external_gimbal[0] = (gimbal_sample_t){ tick, 0.1f, true };
    world_heading_update(0.2f, 0.0f, tick);
}
int main(void)
{
    assert(!imu_is_fresh(0));
    actChassis = CHASSIS_AUTO; world_heading_nav(true);
    /* 初始化依赖：有导航和 IMU 不等于已有世界系对齐。 */
    for (uint32_t tick = 100; tick < 150; tick++)
    { observe(tick, 0.5f, true); sample(tick); assert(!world_heading_data.aligned); }
    observe(150, 0.5f, true); sample(150);
    assert(world_heading_data.aligned && fabsf(world_heading_data.world_yaw_rad - 0.4f) < 1e-5f);
    /* 单次雷达异常、过期或残差过大仅拒绝校正，不误清有效 IMU/既有对齐。 */
    float offset = yaw_offset_rad;
    observe(151, 2.0f, true); sample(151); assert(yaw_offset_rad == offset && imu_is_fresh(151));
    observe(152, 0.6f, false); sample(152); assert(yaw_offset_rad == offset);
    observe(1, 0.6f, true); sample(153); assert(yaw_offset_rad == offset);
    observe(154, 0.6f, true); sample(154); assert(yaw_offset_rad > offset && aligned);
    /* IMU 异常立即清对齐；下拍恢复原始姿态但须重新静置对齐。 */
    world_heading_update(NAN, 0, 155); assert(!imu_data.valid && !world_heading_data.aligned);
    observe(156, 0.5f, true); sample(156); assert(imu_data.valid && !aligned);
    world_heading_nav(false); sample(157); assert(!aligned);
    world_heading_nav(true);
    for (uint32_t tick = 158; tick <= 208; tick++) sample(tick);
    /* 云台角度无效、停更、无历史时都不能伪造对齐。 */
    external_gimbal[0].angle_valid = false; observe(208, 0.5f, true);
    world_heading_update(0.2f, 0, 208); assert(!aligned);
    external_gimbal[0].angle_valid = true; external_now = 229;
    observe(208, 0.5f, true); world_heading_update(0.2f, 0, 209); assert(!aligned);
    external_count = 0; observe(209, 0.5f, true);
    world_heading_update(0.2f, 0, 210); assert(!aligned);
    observe(211, 0.5f, true); sample(211); assert(aligned);
    /* 真实历史插值：±π 环绕、tick 环绕、时间范围、长空洞拒绝。 */
    imu_history_head = 2; imu_history_count = 2;
    imu_history[0].tick = UINT32_MAX - 4U; imu_history[0].yaw_rad = 3.13f;
    imu_history[1].tick = 5; imu_history[1].yaw_rad = -3.13f;
    float out; assert(interpolate_imu_history(0, &out) && fabsf(out) > 3.13f);
    assert(!interpolate_imu_history(6, &out));
    imu_history[1].tick = 40; assert(!interpolate_imu_history(0, &out));
    clock_tick = 1; assert(osKernelGetTickCount() == 1);
    puts("融合: 初始化静置、有效对齐、雷达异常拒绝、IMU异常、导航离线、云台失效/停更/恢复与真实历史插值通过");
}
'''
port_header = '#include "' + str(ROOT / 'user/control/chassis/chassis_port.h') + '"\n'
port_support = r'''
#define CAN_COMMUN_GIMBAL_TIMEOUT_MS 20U
#define TWO_PI 6.28318530718f
#define JUDGE_DATA_ROBOT_STATUS 0U
#define JUDGE_DATA_POWER_HEAT 1U
imu_data_t imu_data;
world_heading_t world_heading_data;
typedef struct { uint32_t tick; bool online, angle_valid; float yaw_angle_rad; } gimbal_data_t;
static gimbal_data_t gimbal_data;
typedef struct { bool online, error; float chassis_power_w; uint8_t cap_energy; } supercap_data_t;
static void supercap_get_data(supercap_data_t *out) { memset(out, 0, sizeof(*out)); }
static struct { struct { unsigned chassis_power_limit; } robot_status;
struct { unsigned buffer_energy; } power_heat; } judge_data;
static bool judge_is_fresh(const void *data, unsigned id, uint32_t tick)
{ (void)data; (void)id; (void)tick; return false; }
static void taskENTER_CRITICAL(void) {}
static void taskEXIT_CRITICAL(void) {}
static float motor_directions[CHASSIS_MOTOR_COUNT] = {1, 1, 1, 1};
static struct { struct { int16_t TorqueCurrent, Speed; uint8_t temp; int32_t Angle; uint16_t MchanicalAngle; } raw;
bool has_feedback; uint32_t feedback_tick; } motor_state[CHASSIS_MOTOR_COUNT];
'''
port_tests = r'''
int main(void)
{
    chassis_feedback_t f;
    clock_tick = 100; chassis_port_feedback(100, true, &f);
    assert(!f.imu_valid && !f.heading_aligned && f.chassis_yaw == 0 && f.yaw_rate == 0);
    imu_data = (imu_data_t){ .yaw_rad = 0.2f, .yaw_rate = 0.1f, .tick = 100, .valid = true };
    world_heading_data.world_yaw_rad = 0.6f; world_heading_data.aligned = true;
    chassis_port_feedback(100, true, &f); assert(f.imu_valid && f.heading_aligned && f.chassis_yaw == 0.6f);
    chassis_port_feedback(100, false, &f); assert(f.imu_valid && !f.heading_aligned && f.chassis_yaw == 0.2f);
    clock_tick = 200; chassis_port_feedback(200, true, &f);
    assert(!f.imu_valid && !f.heading_aligned && f.chassis_yaw == 0 && f.yaw_rate == 0);
    imu_data.tick = 200; imu_data.valid = false; chassis_port_feedback(200, true, &f); assert(!f.imu_valid);
    imu_data.tick = UINT32_MAX - 49U; imu_data.valid = true; clock_tick = 49;
    chassis_port_feedback(49, true, &f); assert(f.imu_valid);
    clock_tick = 50; chassis_port_feedback(50, true, &f); assert(!f.imu_valid);
    imu_data.tick = 50; lock_result = -1; memset(&f, 0xFF, sizeof(f));
    chassis_port_feedback(50, true, &f); assert(!f.imu_valid && f.chassis_yaw == 0 && !f.motors[0].online);
    lock_result = 0; chassis_port_feedback(50, true, &f); assert(f.imu_valid && f.heading_aligned);
    puts("底盘反馈消费: 初始化无效、原始/世界航向、异常、过期、tick环绕、锁失败安全默认及恢复通过");
}
'''
cases = {
    'chassis_feedback': common + header + config + port_header + port_support + freshness
        + extract('user/control/chassis/chassis_port.c',
                  'void chassis_port_feedback(uint32_t tick, bool use_world_heading, chassis_feedback_t *feedback)')
        + port_tests,
    'fusion': common + header + config + fusion_support + freshness + fusion_functions + fusion_tests,
    'heading': common + header + config + heading_support + freshness
        + extract('user/control/heading/world_heading.c',
                  'void world_heading_update(float raw_yaw_rad, float yaw_rate, uint32_t now_tick)')
        + heading_tests,
    'imu_commun': common + header + config + comm_support + freshness
        + extract('user/control/commun/can_commun.c', 'void can_send_imu(void)')
        + extract('user/control/commun/uart_commun.c', 'static bool uart_send_state(uint32_t now_tick)')
        + extract('user/control/commun/uart_commun.c', 'void uart_send_update(uint32_t now_tick)')
        + comm_tests,
}
with tempfile.TemporaryDirectory(prefix='sentry-imu-regression-') as directory:
    for name, source in cases.items():
        path = Path(directory) / (name + '.c')
        binary = Path(directory) / name
        path.write_text(source)
        subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                        '-fsanitize=address,undefined', '-fno-pie', '-no-pie',
                        str(path), '-lm', '-o', str(binary)], check=True)
        subprocess.run([str(binary)], check=True)
