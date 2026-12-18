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
freshness = (extract('user/control/heading/world_heading.c', 'bool imu_is_fresh(uint32_t now_tick)')
    + extract('user/control/heading/world_heading.c', 'bool world_heading_is_fresh(uint32_t now_tick)'))
heading_support = r'''
#define CHASSIS_AUTO 1U
static uint32_t actChassis;
imu_data_t imu_data;
world_heading_t world_heading_data;
static bool nav_online_state, prev_imu_valid, has_accepted_radar, has_radar_yaw;
static float prev_imu_yaw, last_radar_yaw_rad;
static uint32_t prev_imu_tick, last_accepted_tick, last_radar_seq, last_radar_rx_tick;
static float angle_wrap(float value) { return remainderf(value, 6.28318530718f); }
static float angle_diff(float a, float b) { return angle_wrap(a - b); }
static void update_radar_observation(uint32_t tick) { (void)tick; }
static bool read_latest_gimbal_angle(float *out) { (void)out; return false; }
'''
heading_tests = r'''
int main(void)
{
    assert(!imu_is_fresh(0));
    world_heading_update(0.0f, 0.1f, 100);
    assert(imu_data.valid && imu_data.tick == 100);
    assert(imu_is_fresh(199) && !imu_is_fresh(200));
    /* 异常样本与源停更是独立场景：异常样本立即无效，不等超时。 */
    world_heading_update(2.0f, 0.1f, 101);
    assert(!imu_data.valid && !imu_is_fresh(101) && !world_heading_data.aligned);
    assert(imu_data.yaw_rad == 0 && imu_data.yaw_rate == 0);
    /* 保持原有跳变恢复基线：下一拍在新基线附近正常恢复。 */
    world_heading_update(2.01f, 0.1f, 102);
    assert(imu_is_fresh(102) && fabsf(imu_data.yaw_rad - 2.01f) < 1e-6f);
    world_heading_update(NAN, 0.0f, 103);
    assert(!imu_data.valid);
    world_heading_update(3.13f, 0.0f, 104);
    world_heading_update(-3.13f, 0.0f, 105);
    assert(imu_data.valid); /* 跨 ±π 不误判跳变。 */
    world_heading_update(0.2f, 0.0f, UINT32_MAX - 49U);
    assert(imu_is_fresh(49U) && !imu_is_fresh(50U));
    lock_result = -1;
    world_heading_update(0.3f, 0.0f, 51U);
    assert(imu_data.tick == UINT32_MAX - 49U && !imu_is_fresh(51U));
    clock_tick = 1; assert(osKernelGetTickCount() == 1);
    (void)last_accepted_tick; (void)last_radar_seq;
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
#define CAN_COMMUN_YAW_RATE_LSB_RAD_S 0.001f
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
    /* 邮箱忙的旧姿态不排队；恢复后仅用新的角速度，且正负超量程饱和钳位。 */
    imu_data.valid = true; imu_data.yaw_rad = 0.3f; imu_data.yaw_rate = -1.5f; imu_data.tick = 202;
    can_result = 1; can_send_imu();
    imu_data.yaw_rad = 0.4f; imu_data.yaw_rate = -12.345f; imu_data.tick = 203; clock_tick = 203;
    can_result = 0; can_send_imu();
    int16_t yaw_rate; memcpy(&yaw_rate, sent_can, sizeof(yaw_rate)); assert(yaw_rate == -12345);
    imu_data.yaw_rate = 40.0f; can_send_imu();
    memcpy(&yaw_rate, sent_can, sizeof(yaw_rate)); assert(yaw_rate == 32767);
    imu_data.yaw_rate = -40.0f; can_send_imu();
    memcpy(&yaw_rate, sent_can, sizeof(yaw_rate)); assert(yaw_rate == -32767);
    uart_send_update(clock_tick); assert(uart_sends == 2);
    /* 本地 IMU 失效但世界航向新鲜：0x1001 仍发送高度可信的世界航向（wz=0），0x312 仍抑制不发假角速度。 */
    imu_data.valid = false;
    world_heading_data = (world_heading_t){ .world_yaw_rad = 0.85f, .tick = 220, .aligned = true };
    clock_tick = 220;
    const unsigned prev_can_sends = can_sends;
    can_send_imu(); assert(can_sends == prev_can_sends);
    uart_send_update(clock_tick); assert(uart_sends == 3);
    float sent_yaw, sent_wz;
    memcpy(&sent_yaw, &tx_buffer[8], sizeof(sent_yaw));
    memcpy(&sent_wz, &tx_buffer[12], sizeof(sent_wz));
    assert(fabsf(sent_yaw - 0.85f) < 1e-6f && sent_wz == 0.0f);
    /* 世界航向也过期（100 ms）后，0x1001 安全停发。 */
    clock_tick = 320;
    uart_send_update(clock_tick); assert(uart_sends == 3);
    (void)tx_start_tick; (void)HAL_UART_AbortTransmit; (void)uart_tx_idle;
    puts("通信: 新鲜样本、停更抑制、异常抑制、无本地IMU世界系续航、裁判不饥饿与最新姿态恢复通过");
}
'''
world_support = heading_support.replace(
    'static void update_radar_observation(uint32_t tick) { (void)tick; }\n'
    'static bool read_latest_gimbal_angle(float *out) { (void)out; return false; }', r'''
#define CAN_COMMUN_GIMBAL_HISTORY_CAPACITY 48U
#define CAN_COMMUN_GIMBAL_TIMEOUT_MS 20U
typedef struct { uint32_t timestamp; float yaw_rad; uint32_t seq; bool valid; } uart_radar_obs_t;
typedef struct { uint32_t tick; float theta_bg_rad; bool angle_valid; } gimbal_sample_t;
static uart_radar_obs_t radar;
static bool radar_pending;
static gimbal_sample_t external_gimbal[48];
static uint8_t external_count;
static uint32_t external_now;
static bool uart_read_radar(uart_radar_obs_t *out)
{ if (!radar_pending) return false; *out = radar; radar_pending = false; return true; }
static uint8_t can_read_history(gimbal_sample_t *out, uint8_t capacity, uint32_t *now)
{
    const uint8_t count = external_count <= capacity ? external_count : capacity;
    if (count > 0U)
    {
        memcpy(out, &external_gimbal[external_count - count], count * sizeof(*out));
    }
    *now = external_now;
    return count;
}
static void update_radar_observation(uint32_t tick);
static bool gimbal_step_ok(const gimbal_sample_t *prev, const gimbal_sample_t *cur);
static bool read_latest_gimbal_angle(float *out);
''')
world_functions = ''.join(extract('user/control/heading/world_heading.c', signature) for signature in [
    'void world_heading_nav(bool nav_online)',
    'void world_heading_update(float raw_yaw_rad, float yaw_rate, uint32_t now_tick)',
    'static void update_radar_observation(uint32_t now_tick)',
    'static bool gimbal_step_ok(const gimbal_sample_t *prev, const gimbal_sample_t *cur)',
    'static bool read_latest_gimbal_angle(float *out_theta_bg)',
])
world_tests = r'''
static void observe(uint32_t tick, float yaw, bool valid)
{ radar = (uart_radar_obs_t){ tick, yaw, radar.seq + 1, valid }; radar_pending = true; }
static void sample_with_gimbal(uint32_t tick, float imu_yaw, float yaw_rate, float theta_bg)
{
    external_count = 1; external_now = tick;
    external_gimbal[0] = (gimbal_sample_t){ tick, theta_bg, true };
    world_heading_update(imu_yaw, yaw_rate, tick);
}
static void sample(uint32_t tick)
{ sample_with_gimbal(tick, 0.2f, 0.0f, 0.1f); }
int main(void)
{
    assert(!imu_is_fresh(0) && !world_heading_is_fresh(0));
    actChassis = CHASSIS_AUTO; world_heading_nav(true);
    /* 首帧有效雷达 + 相对角立即对齐，完全独立于底盘本地 IMU 角度与角速度。 */
    observe(100, 0.5f, true); sample_with_gimbal(100, 1.8f, 12.0f, 0.1f);
    assert(world_heading_data.aligned && world_heading_is_fresh(100));
    assert(fabsf(world_heading_data.world_yaw_rad - 0.4f) < 1e-5f);
    /* 雷达显式无效、NAN、过期或非单调时间戳帧拒绝更新，不误清既有对齐。 */
    observe(101, 0.6f, false); sample(101);
    assert(world_heading_data.aligned && fabsf(world_heading_data.world_yaw_rad - 0.4f) < 1e-5f);
    observe(102, NAN, true); sample(102);
    assert(world_heading_data.aligned && fabsf(world_heading_data.world_yaw_rad - 0.4f) < 1e-5f);
    observe(1, 0.6f, true); sample(103);
    assert(world_heading_data.aligned && fabsf(world_heading_data.world_yaw_rad - 0.4f) < 1e-5f);
    observe(100, 0.6f, true); sample(104);
    assert(world_heading_data.aligned && fabsf(world_heading_data.world_yaw_rad - 0.4f) < 1e-5f);
    /* 有效新雷达帧直接刷新世界航向，不经底盘 IMU 互补滤波、不受本地 IMU 跳变或 NAN 影响。 */
    observe(110, 2.5f, true); sample_with_gimbal(110, NAN, NAN, 0.1f);
    assert(!imu_data.valid && world_heading_data.aligned && fabsf(world_heading_data.world_yaw_rad - 2.4f) < 1e-5f);
    /* 云台 0x320 有界 0~4 ms 线性外推：4 ms 周期、10 rad/s 旋转，超过 4 ms 钳位，超过 20 ms 掉对齐。 */
    observe(124, 1.0f, true);
    external_count = 2;
    external_gimbal[0] = (gimbal_sample_t){ 120, 0.10f, true };
    external_gimbal[1] = (gimbal_sample_t){ 124, 0.14f, true };
    external_now = 124; world_heading_update(NAN, NAN, 124);
    assert(world_heading_data.aligned && fabsf(world_heading_data.world_yaw_rad - 0.86f) < 1e-5f);
    external_now = 126; world_heading_update(NAN, NAN, 126);
    assert(world_heading_data.aligned && fabsf(world_heading_data.world_yaw_rad - 0.84f) < 1e-5f);
    external_now = 128; world_heading_update(NAN, NAN, 128);
    assert(world_heading_data.aligned && fabsf(world_heading_data.world_yaw_rad - 0.82f) < 1e-5f);
    external_now = 134; world_heading_update(NAN, NAN, 134);
    assert(world_heading_data.aligned && fabsf(world_heading_data.world_yaw_rad - 0.82f) < 1e-5f);
    external_now = 145; world_heading_update(NAN, NAN, 145);
    assert(!world_heading_data.aligned && !world_heading_is_fresh(145));
    /* 相邻帧间隔 < 2 ms（CAN 粘包）或 > 10 ms（丢包）退回零阶保持，不放大噪声或跨空洞盲推。 */
    observe(150, 1.0f, true);
    external_count = 2;
    external_gimbal[0] = (gimbal_sample_t){ 149, 0.10f, true };
    external_gimbal[1] = (gimbal_sample_t){ 150, 0.14f, true };
    external_now = 152; world_heading_update(0.0f, 0.0f, 152);
    assert(world_heading_data.aligned && fabsf(world_heading_data.world_yaw_rad - 0.86f) < 1e-5f);
    external_gimbal[0] = (gimbal_sample_t){ 138, 0.02f, true };
    external_gimbal[1] = (gimbal_sample_t){ 150, 0.14f, true };
    external_now = 152; world_heading_update(0.0f, 0.0f, 152);
    assert(world_heading_data.aligned && fabsf(world_heading_data.world_yaw_rad - 0.86f) < 1e-5f);
    /* 外推速率钳位到 ±40 rad/s；超过跳变门限的云台坏帧直接拒收掉对齐。 */
    external_gimbal[0] = (gimbal_sample_t){ 150, 0.00f, true };
    external_gimbal[1] = (gimbal_sample_t){ 154, 0.40f, true };
    external_now = 156; world_heading_update(0.0f, 0.0f, 156);
    assert(world_heading_data.aligned && fabsf(world_heading_data.world_yaw_rad - (1.0f - 0.48f)) < 1e-5f);
    external_gimbal[1] = (gimbal_sample_t){ 154, 1.00f, true };
    external_now = 156; world_heading_update(0.0f, 0.0f, 156);
    assert(!world_heading_data.aligned);
    /* 跨 ±π 与 uint32 tick 环绕外推连续正确。 */
    observe(204, 0.0f, true);
    external_gimbal[0] = (gimbal_sample_t){ 200, 3.12f, true };
    external_gimbal[1] = (gimbal_sample_t){ 204, angle_wrap(3.16f), true };
    external_now = 206; world_heading_update(0.0f, 0.0f, 206);
    assert(world_heading_data.aligned && fabsf(angle_diff(world_heading_data.world_yaw_rad, angle_wrap(-3.18f))) < 1e-4f);
    /* 雷达超 100 ms（自最后接受时刻 206 起）未更新安全掉对齐；收新雷达后即使无本地 IMU 也立即恢复。 */
    uint32_t t = 206U + WORLD_HEADING_RADAR_TIMEOUT_MS - 1U;
    sample_with_gimbal(t, NAN, NAN, 0.2f);
    assert(world_heading_data.aligned && world_heading_is_fresh(t));
    t = 206U + WORLD_HEADING_RADAR_TIMEOUT_MS;
    sample_with_gimbal(t, NAN, NAN, 0.2f);
    assert(!world_heading_data.aligned && !world_heading_is_fresh(t));
    t += 5U; observe(t, 0.9f, true); sample_with_gimbal(t, NAN, NAN, 0.1f);
    assert(!imu_data.valid && world_heading_data.aligned && fabsf(world_heading_data.world_yaw_rad - 0.8f) < 1e-5f);
    /* uint32_t tick 环绕下的两帧外推与雷达新鲜度正常。 */
    world_heading_nav(false); sample(t + 1U); assert(!world_heading_data.aligned);
    world_heading_nav(true);
    observe(2U, 1.0f, true);
    external_count = 2;
    external_gimbal[0] = (gimbal_sample_t){ UINT32_MAX - 1U, 0.10f, true };
    external_gimbal[1] = (gimbal_sample_t){ 2U, 0.14f, true };
    external_now = 4U; world_heading_update(0.0f, 0.0f, 4U);
    assert(world_heading_data.aligned && fabsf(world_heading_data.world_yaw_rad - 0.84f) < 1e-5f);
    /* 云台无效、超时或无历史时不能伪造对齐。 */
    external_gimbal[0] = (gimbal_sample_t){ 10U, 0.1f, false }; external_count = 1; external_now = 10U;
    observe(10U, 0.5f, true); world_heading_update(0.2f, 0, 10U); assert(!world_heading_data.aligned);
    external_gimbal[0].angle_valid = true; external_now = 31U;
    observe(31U, 0.5f, true); world_heading_update(0.2f, 0, 31U); assert(!world_heading_data.aligned);
    external_count = 0; observe(32U, 0.5f, true);
    world_heading_update(0.2f, 0, 32U); assert(!world_heading_data.aligned);
    clock_tick = 1; assert(osKernelGetTickCount() == 1);
    puts("航向: 纯雷达+0x320有界0~4ms外推、跨±π/tick环绕、异常门控与100ms超时停机通过");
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
typedef struct { bool online, error, output_on; float chassis_power_w; uint8_t cap_energy; } supercap_data_t;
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
    world_heading_data = (world_heading_t){ .world_yaw_rad = 0.6f, .tick = 100, .aligned = true };
    chassis_port_feedback(100, true, &f); assert(f.imu_valid && f.heading_aligned && f.chassis_yaw == 0.6f);
    chassis_port_feedback(100, false, &f); assert(f.imu_valid && !f.heading_aligned && f.chassis_yaw == 0.2f);
    /* 本地 IMU 过期但世界航向仍在 100 ms 新鲜期内：自动导航继续输出世界航向，遥控则安全归零。 */
    world_heading_data.tick = 150;
    clock_tick = 200; chassis_port_feedback(200, true, &f);
    assert(!f.imu_valid && f.heading_aligned && f.chassis_yaw == 0.6f && f.yaw_rate == 0.0f);
    chassis_port_feedback(200, false, &f);
    assert(!f.imu_valid && !f.heading_aligned && f.chassis_yaw == 0.0f && f.yaw_rate == 0.0f);
    /* 世界航向也过期（250 - 150 >= 100 ms）后双失效安全归零。 */
    clock_tick = 250; chassis_port_feedback(250, true, &f);
    assert(!f.imu_valid && !f.heading_aligned && f.chassis_yaw == 0.0f && f.yaw_rate == 0.0f);
    imu_data.tick = 200; imu_data.valid = false; chassis_port_feedback(200, true, &f); assert(!f.imu_valid);
    imu_data.tick = UINT32_MAX - 49U; imu_data.valid = true;
    world_heading_data.tick = UINT32_MAX - 48U; clock_tick = 49;
    chassis_port_feedback(49, true, &f); assert(f.imu_valid && f.heading_aligned);
    clock_tick = 50; chassis_port_feedback(50, true, &f); assert(!f.imu_valid && f.heading_aligned);
    clock_tick = 51; chassis_port_feedback(51, true, &f); assert(!f.imu_valid && !f.heading_aligned);
    imu_data.tick = 50; world_heading_data.tick = 50; lock_result = -1; memset(&f, 0xFF, sizeof(f));
    chassis_port_feedback(50, true, &f); assert(!f.imu_valid && !f.heading_aligned && f.chassis_yaw == 0 && !f.motors[0].online);
    lock_result = 0; chassis_port_feedback(50, true, &f); assert(f.imu_valid && f.heading_aligned);
    puts("底盘反馈消费: 初始化无效、原始/世界航向、无本地IMU导航续航、双失效过期、tick环绕与锁失败通过");
}
'''
cases = {
    'chassis_feedback': common + header + config + port_header + port_support + freshness
        + extract('user/control/chassis/chassis_port.c',
                  'void chassis_port_feedback(uint32_t tick, bool use_world_heading, chassis_feedback_t *feedback)')
        + port_tests,
    'world_heading': common + header + config + world_support + freshness + world_functions + world_tests,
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
