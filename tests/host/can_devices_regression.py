#!/usr/bin/env python3
"""当前 CAN 设备消费路径回归；--case enable-loss 保留使能帧丢失的失败复现。"""
from pathlib import Path
import argparse
import re
import runpy
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
base = runpy.run_path(str(Path(__file__).with_name("can_regression.py")))
extract = base["extract"]
source = base["source"].replace("int main(void)", "static int regression_main(void)")
# 保留现有函数的编译与断言；HAL 桩只模拟同步复制/异步完成，不模拟物理总线。
source = source.replace('puts("CAN 任务: 未启动事件保留、无新通知恢复、过期运动拒绝/中立停止交接通过");',
                        'puts("CAN 任务: 未启动事件保留、无新通知恢复、过期运动拒绝/中立停止交接通过"); return 0;')
source = source.replace("static bool hal_fail, init_fail, watch_expired;", "static bool hal_fail, init_fail, watch_expired;\nstatic bool filter_fail, start_fail, notify_fail, stop_fail, deactivate_fail, rx_fail, abort_fail;")
source = source.replace("(void)h; (void)mailbox; abort_count++;", "(void)h; (void)mailbox; abort_count++; if (abort_fail) return HAL_ERROR;")
source = source.replace("{ (void)h; (void)f; return HAL_OK; }", "{ (void)h; assert(f->SlaveStartFilterBank == 14U); assert(f->FilterBank == (h->Instance == CAN1 ? 0U : 14U)); assert(f->FilterFIFOAssignment == (h->Instance == CAN1 ? CAN_FILTER_FIFO0 : CAN_FILTER_FIFO1)); return filter_fail ? HAL_ERROR : HAL_OK; }")
source = source.replace("{ h->State = HAL_CAN_STATE_LISTENING; return HAL_OK; }", "{ if (start_fail) return HAL_ERROR; h->State = HAL_CAN_STATE_LISTENING; return HAL_OK; }")
source = source.replace("{ h->State = 1; return HAL_OK; }", "{ if (stop_fail) return HAL_ERROR; h->State = 1; return HAL_OK; }")
source = source.replace("assert(n == CAN_IT_RX_FIFO0_MSG_PENDING || n == CAN_IT_RX_FIFO1_MSG_PENDING); return HAL_OK;", "assert(n == CAN_IT_RX_FIFO0_MSG_PENDING || n == CAN_IT_RX_FIFO1_MSG_PENDING); return notify_fail ? HAL_ERROR : HAL_OK;")
source = source.replace("*header = rx_header; memset(data, 0xAA, 8);", "if (rx_fail) return HAL_ERROR; *header = rx_header; memcpy(data, rx_bytes, 8);")
source = source.replace("static unsigned rx_remaining;", "static unsigned rx_remaining;\nstatic uint8_t rx_bytes[8];")
source += r'''
#include <math.h>
#include "motor.h"
#include "super_capacitor.h"
#include "chassis_port.h"
typedef unsigned UBaseType_t;
static unsigned critical_depth;
#define taskENTER_CRITICAL() (++critical_depth)
#define taskEXIT_CRITICAL() assert(critical_depth-- > 0)
#define taskENTER_CRITICAL_FROM_ISR() (critical_depth++)
#define taskEXIT_CRITICAL_FROM_ISR(saved) do { assert(critical_depth == (saved) + 1); critical_depth = (saved); } while (0)
static HAL_StatusTypeDef HAL_CAN_DeactivateNotification(CAN_HandleTypeDef *h, uint32_t n)
{ (void)h; (void)n; return deactivate_fail ? HAL_ERROR : HAL_OK; }
'''
source += extract("user/control/can/user_can.c", "user_can_stop")
source += extract("user/control/can/user_can.c", "user_can_callback")
for name in ("HAL_CAN_RxFifo0MsgPendingCallback", "HAL_CAN_RxFifo1MsgPendingCallback"):
    source += extract("user/control/can/user_can.c", name)
cap_path = "user/module/supercapacitor/super_capacitor.c"
cap_text = (ROOT / cap_path).read_text()
source += cap_text[cap_text.index("/* 电容协议"):cap_text.index("void supercap_update_status")]
for name in ("supercap_update_status", "supercap_mark_legacy", "supercap_get_data", "supercap_build_cmd", "supercap_build_enable"):
    source += extract(cap_path, name)
comm_text = base["comm_text"]
source += "\n".join(re.findall(r"^#define CAN_COMMUN_.*$", comm_text, re.M)) + "\n"
source += comm_text[comm_text.index("gimbal_data_t gimbal_data;"):comm_text.index("static user_can_tx_t remote_tx;")]
source += extract(base["comm_path"], "can_on_rx")
source = source.replace("bool can_commun_init(void) { return user_can_start(&hcan2); }", "static void can_on_rx(CAN_HandleTypeDef *handle, const user_can_frame_t *frame);\n" + extract(base["comm_path"], "can_commun_init"))
source += extract(base["comm_path"], "can_read_history")
source = source.replace("void can_send_gimbal(void) {}", "static void task_can_send_gimbal(void) {}")
source = source.replace("            can_send_gimbal();", "            task_can_send_gimbal();")
source = source.replace("void can_send_radar(uint32_t t, float y, bool v)", "static void task_can_send_radar(uint32_t t, float y, bool v)")
source = source.replace("                can_send_radar(radar_obs.timestamp, radar_obs.yaw_rad, radar_obs.valid);", "                task_can_send_radar(radar_obs.timestamp, radar_obs.yaw_rad, radar_obs.valid);")
source += '#include "angle.h"\nstatic gimbal_active_t gimbal_active;\nstatic uint32_t gimbal_active_tick;\n'
source += extract("user/algorithm/angle/angle.c", "angle_wrap")
for name in ("can_update_gimbal", "can_send_gimbal", "can_send_radar"):
    source += extract(base["comm_path"], name)
port_path = "user/control/chassis/chassis_port.c"
port_text = (ROOT / port_path).read_text()
assert "CHASSIS_CAN_BUS" not in port_text
assert "CHASSIS_CAN_HANDLE" not in port_text
assert "CHASSIS_CAN_BUS" not in (ROOT / "user/control/chassis/chassis_port_config.h").read_text()
source += port_text[port_text.index("#define TWO_PI"):port_text.index("_Static_assert")]
source += port_text[port_text.index("typedef struct"):port_text.index("static void on_can_frame")]
for name in ("motor_angle_difference", "RM3508_Receive"):
    source += extract("user/module/motor/motor.c", name)
for name in ("float_constrain", "float_rounding"):
    source += extract("user/algorithm/pid/pid.c", name)
source += extract(port_path, "on_can_frame")
for name in ("chassis_port_init", "chassis_port_send", "chassis_port_supercap"):
    source += extract(port_path, name)
source += r'''
static void devices_reset(void)
{
    reset(); filter_fail = start_fail = notify_fail = stop_fail = deactivate_fail = rx_fail = abort_fail = false;
    memset(motor_state, 0, sizeof(motor_state)); memset(&capacitor_data, 0, sizeof(capacitor_data));
    memset(&gimbal_data, 0, sizeof(gimbal_data)); memset(gimbal_history, 0, sizeof(gimbal_history));
    gimbal_history_head = gimbal_history_count = 0;
    has_rx = has_legacy_rx = false; last_rx_tick = legacy_rx_tick = 0; critical_depth = 0;
    supercap_enable_sent = supercap_offline_timed = false; supercap_offline_tick = 0;
    memset(&supercap_enable_tx, 0, sizeof(supercap_enable_tx));
    can1_rx_cb = can2_rx_cb = NULL;
    assert(chassis_port_init() && can_commun_init());
    assert(can1_rx_cb == on_can_frame && can2_rx_cb == can_on_rx);
}
static void receive(unsigned bus, uint32_t id, uint32_t ide, uint32_t rtr, uint32_t length, const uint8_t *bytes)
{
    rx_header = (CAN_RxHeaderTypeDef){.StdId = id, .ExtId = id, .IDE = ide, .RTR = rtr, .DLC = length};
    memcpy(rx_bytes, bytes, 8); rx_remaining = 1;
    if (bus == 1) HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
    else HAL_CAN_RxFifo1MsgPendingCallback(&hcan2);
}
static void mailboxes_free(void) { host_can1.TSR = host_can2.TSR = 7U << 26; }
static void can2_mailboxes_free(void) { host_can2.TSR = 7U << 26; }
static int command(unsigned packet, unsigned slot)
{ return (int16_t)((submitted[packet][2 * slot] << 8) | submitted[packet][2 * slot + 1]); }
static void test_bus_isolation(void)
{
    devices_reset(); uint8_t bytes[8] = {0}; const float output[4] = {0};
    const uint32_t motor_id = CHASSIS_MOTOR_FEEDBACK_ID_BASE + motor_ids[0] - CHASSIS_MOTOR_FIRST_ID;
    receive(2, motor_id, CAN_ID_STD, CAN_RTR_DATA, 8, bytes); assert(!motor_state[0].has_feedback);
    receive(1, SUPER_CAPACITOR_RX_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes); assert(!has_rx);
    receive(1, CAN_COMMUN_GIMBAL_FEEDBACK_ID, CAN_ID_STD, CAN_RTR_DATA, 5, bytes); assert(!gimbal_data.online);
    receive(1, motor_id, CAN_ID_STD, CAN_RTR_DATA, 8, bytes); assert(motor_state[0].has_feedback);
    receive(2, SUPER_CAPACITOR_RX_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes); assert(has_rx);
    receive(2, CAN_COMMUN_GIMBAL_FEEDBACK_ID, CAN_ID_STD, CAN_RTR_DATA, 5, bytes); assert(gimbal_data.online);
    host_can1.ESR = CAN_ESR_BOFF; assert(!chassis_port_send(output));
    can_send_gimbal(); chassis_port_supercap(85, 30, true, false); assert(submit_count == 2);
    host_can1.ESR = 0; host_can2.ESR = CAN_ESR_BOFF; assert(chassis_port_send(output));
    can_send_gimbal(); chassis_port_supercap(85, 30, true, false); assert(submit_count == 3);
    puts("CAN 总线: 电机固定 CAN1、板间/电容固定 CAN2、实际回调注册及跨总线接收/bus-off隔离通过");
}
static void test_start_stop(void)
{
    devices_reset(); assert(user_can_start(&hcan1) && abort_count == 0);
    hcan1.State = 1; filter_fail = true; assert(!user_can_start(&hcan1)); filter_fail = false;
    start_fail = true; assert(!user_can_start(&hcan1)); start_fail = false;
    notify_fail = true; assert(!user_can_start(&hcan1) && hcan1.State != HAL_CAN_STATE_LISTENING);
    notify_fail = false; assert(user_can_start(&hcan1));
    deactivate_fail = true; assert(!user_can_stop(&hcan1)); deactivate_fail = false;
    stop_fail = true; assert(!user_can_stop(&hcan1)); stop_fail = false;
    assert(user_can_stop(&hcan1)); assert(user_can_stop(&hcan1));
    hcan2.State = 1; assert(user_can_start(&hcan2));
    uint8_t bytes[8] = {0}; user_can_tx_t tx = {0};
    assert(user_can_submit(&hcan1, 0x800, bytes, 8, &tx) == HAL_ERROR);
    assert(user_can_submit(&hcan2, 0x7ff, bytes, 9, &tx) == HAL_ERROR);
    assert(user_can_submit(NULL, 1, bytes, 8, &tx) == HAL_ERROR);
    assert(user_can_submit(&hcan2, 1, NULL, 8, &tx) == HAL_ERROR);
    assert(user_can_submit(&hcan2, 0x7ff, bytes, 0, &tx) == HAL_OK);
    abort_fail = true; assert(user_can_abort(&hcan2, &tx) == HAL_ERROR && tx.state == USER_CAN_TX_SUBMITTED);
    abort_fail = false; assert(user_can_abort(&hcan2, &tx) == HAL_OK && tx.state == USER_CAN_TX_ABORTING);
    finish(&hcan2, 0, 0); user_can_poll(&hcan2, &tx); assert(tx.state == USER_CAN_TX_FAILED);
    puts("CAN 起停: 两总线过滤配置、过滤/启动/通知/停止失败、参数边界和中止失败可重试通过");
}
static void test_motors(void)
{
    devices_reset(); assert(chassis_port_init());
    const float output[4] = {100, -200, 300, -400};
    assert(chassis_port_send(output));
    for (unsigned slot = 0; slot < 4; slot++) assert(command(0, slot) == 0);
    uint8_t bytes[8] = {0x12, 0x34, 0xff, 0x9c, 0x80, 0x00, 60, 0};
    for (unsigned i = 0; i < 4; i++)
    {
        const unsigned id = CHASSIS_MOTOR_FEEDBACK_ID_BASE + motor_ids[i] - CHASSIS_MOTOR_FIRST_ID;
        for (unsigned length = 0; length < 16; length++)
        {
            receive(1, id, CAN_ID_STD, CAN_RTR_DATA, length, bytes);
            if (length != 8) assert(motor_state[i].has_feedback == (length > 8));
        }
        assert(motor_state[i].raw.Speed == -100 && motor_state[i].raw.TorqueCurrent == -32768);
    }
    motor_state_t saved[4]; memcpy(saved, motor_state, sizeof(saved)); clock_tick = 10;
    receive(1, 0x202, CAN_ID_EXT, CAN_RTR_DATA, 8, bytes);
    receive(1, 0x202, CAN_ID_STD, CAN_RTR_REMOTE, 8, bytes);
    receive(1, 0x205, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    rx_fail = true; receive(1, 0x202, CAN_ID_STD, CAN_RTR_DATA, 8, bytes); rx_fail = false;
    assert(memcmp(saved, motor_state, sizeof(saved)) == 0);
    clock_tick = 40; mailboxes_free(); assert(chassis_port_send(output));
    for (unsigned i = 0; i < 4; i++) assert(command(1, motor_ids[i] - 1) == (int)output[i]);
    clock_tick = 41; mailboxes_free(); assert(chassis_port_send(output));
    for (unsigned slot = 0; slot < 4; slot++) assert(command(2, slot) == 0);
    receive(1, 0x202, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    mailboxes_free(); const float invalid[4] = {NAN, INFINITY, -INFINITY, 1}; assert(chassis_port_send(invalid));
    for (unsigned slot = 0; slot < 4; slot++) assert(command(3, slot) == 0);
    clock_tick = UINT32_MAX - 10; receive(1, 0x202, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    clock_tick = 29; mailboxes_free(); assert(chassis_port_send(output)); assert(command(4, 1) == 100);
    clock_tick = 30; mailboxes_free(); assert(chassis_port_send(output)); assert(command(5, 1) == 0);
    host_can1.ESR = CAN_ESR_BOFF; assert(!chassis_port_send(output)); host_can1.ESR = 0;
    hal_fail = true; mailboxes_free(); assert(!chassis_port_send(output)); hal_fail = false;
    puts("CAN 电机: 真实 RM3508 解码、ID/IDE/RTR/DLC/读失败隔离、40/41ms离线零输出、NaN/Inf、tick环绕、发送失败通过");
}
static void status_bytes(uint8_t *bytes, float power, uint8_t error, uint8_t energy)
{
    const uint16_t raw = (uint16_t)lroundf((power + 256.0f) * 64.0f);
    memset(bytes, 0, 8); bytes[0] = error;
    bytes[1] = (uint8_t)raw; bytes[2] = (uint8_t)(raw >> 8);
    bytes[3] = 0; bytes[4] = 0x40; bytes[7] = energy;
}
static void test_cap_gimbal(void)
{
    devices_reset(); supercap_data_t data; uint8_t bytes[8];
    supercap_get_data(&data); assert(!data.online);
    status_bytes(bytes, 80.5f, 0, 200); clock_tick = 1;
    receive(2, SUPER_CAPACITOR_RX_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    supercap_get_data(&data); assert(data.online && !data.error && data.chassis_power_w == 80.5f && data.cap_energy == 200);
    for (unsigned length = 0; length < 16; length++)
    {
        if (length == 8) continue;
        status_bytes(bytes, 20, 1, 10); clock_tick = 20;
        receive(2, SUPER_CAPACITOR_RX_ID, CAN_ID_STD, CAN_RTR_DATA, length, bytes);
        supercap_get_data(&data); assert(!data.error && data.chassis_power_w == 80.5f);
    }
    receive(2, SUPER_CAPACITOR_RX_ID, CAN_ID_EXT, CAN_RTR_DATA, 8, bytes);
    receive(2, SUPER_CAPACITOR_RX_ID, CAN_ID_STD, CAN_RTR_REMOTE, 8, bytes);
    receive(2, SUPER_CAPACITOR_RX_ID + 1, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    /* 0x051 只标记旧版在场，不能覆盖有效数据或刷新 0x052 接收 tick；在 0x052 在线时 legacy_seen 保持 false。 */
    status_bytes(bytes, 20, 1, 0);
    receive(2, SUPERCAP_LEGACY_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    clock_tick = 101; supercap_get_data(&data); assert(data.online && !data.error && !data.legacy_seen && data.cap_energy == 200);
    clock_tick = 102; supercap_get_data(&data); assert(!data.online);
    status_bytes(bytes, -5.0f, 0xC2, 250); receive(2, SUPER_CAPACITOR_RX_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    supercap_get_data(&data); assert(data.online && data.error && data.output_on && data.chassis_power_w == -5.0f && !data.legacy_seen);
    status_bytes(bytes, 0, 0xC0, 0); receive(2, SUPER_CAPACITOR_RX_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    supercap_get_data(&data); assert(data.online && !data.error && data.output_on);
    clock_tick = UINT32_MAX - 10; receive(2, SUPER_CAPACITOR_RX_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    clock_tick = 89; supercap_get_data(&data); assert(data.online); clock_tick = 90; supercap_get_data(&data); assert(!data.online);
    for (unsigned i = 0; i < 60; i++)
    { clock_tick = i; int16_t yaw = (int16_t)i; memcpy(bytes, &yaw, 2); bytes[2] = 1; bytes[3] = 1; bytes[4] = 1; receive(2, 0x320, CAN_ID_STD, CAN_RTR_DATA, 5, bytes); }
    gimbal_sample_t history[48]; uint32_t now; assert(can_read_history(history, 48, &now) == 48);
    assert(history[0].tick == 12 && history[47].tick == 59 && now == 59);
    assert(can_read_history(history, 2, &now) == 2 && history[0].tick == 58);
    assert(gimbal_data.online && gimbal_data.pitch_status == 1 && gimbal_data.energy_mechanis_done && gimbal_data.angle_valid);
    assert(fabsf(gimbal_data.yaw_angle_rad - 0.0059f) < 1e-7f);
    clock_tick = 60; bytes[2] = 0; bytes[3] = 0;
    int16_t yaw = 32767; memcpy(bytes, &yaw, 2); bytes[4] = 1;
    receive(2, 0x320, CAN_ID_STD, CAN_RTR_DATA, 5, bytes);
    assert(!gimbal_data.angle_valid && gimbal_data.yaw_angle_rad == 0.0f && gimbal_data.tick == 60);
    bytes[4] = 0; receive(2, 0x320, CAN_ID_STD, CAN_RTR_DATA, 5, bytes); assert(!gimbal_data.angle_valid);
    assert(critical_depth == 0);
    puts("CAN 电容/云台: 正常状态、0x051忽略且不刷新、100/101ms超时、错误清除自动恢复、tick环绕、历史环绕和角度有效位通过");
}
static void test_cap_commands(void)
{
    devices_reset(); chassis_port_supercap(85, 30, false, true);
    assert(submit_count == 1 && submitted[0][0] == 0x80 && submitted[0][1] == 85 && submitted[0][3] == 30);
    clock_tick = 499; mailboxes_free(); chassis_port_supercap(85, 30, false, true); assert(submit_count == 2);
    clock_tick = 500; chassis_port_supercap(85, 30, false, true); assert(submit_count == 2);
    mailboxes_free(); hal_fail = true; chassis_port_supercap(85, 30, true, true); assert(!supercap_enable_sent);
    hal_fail = false; chassis_port_supercap(85, 30, true, true); assert(submit_count == 3 && submitted[2][0] == 0x83);
    finish(&hcan2, supercap_enable_tx.mailbox == CAN_TX_MAILBOX0 ? 0U : supercap_enable_tx.mailbox == CAN_TX_MAILBOX1 ? 1U : 2U, CAN_TSR_TXOK0);
    host_can2.TSR |= 7U << 26;
    chassis_port_supercap(85, 30, true, true); assert(submitted[3][0] == 0x81);
    can2_mailboxes_free(); chassis_port_supercap(85, 30, true, false); assert(submitted[4][0] == 0x80);
    clock_tick = 501; can2_mailboxes_free(); chassis_port_supercap(85, 30, false, false);
    clock_tick = 2500; chassis_port_supercap(85, 30, false, false);
    clock_tick = 2501; can2_mailboxes_free(); chassis_port_supercap(85, 30, true, true);
    assert(submit_count == 7 && submitted[6][0] == 0x81);
    for (unsigned i = 0; i < submit_count; i++) if (i != 2) assert((submitted[i][0] & SUPERCAP_RESTART) == 0);
    puts("CAN 电容指令: 离线探测499/500ms、提交失败重试、错误不主动使能、成功重启一次且离线不再重启通过");

    /* 未确认成功的首帧遇到离线须中止，重连后补齐唯一一次成功重启。 */
    devices_reset(); chassis_port_supercap(85, 30, true, true); assert(submitted[0][0] == 0x83);
    chassis_port_supercap(85, 30, false, true); assert(supercap_enable_tx.state == USER_CAN_TX_ABORTING);
    finish(&hcan2, supercap_enable_tx.mailbox == CAN_TX_MAILBOX0 ? 0U : supercap_enable_tx.mailbox == CAN_TX_MAILBOX1 ? 1U : 2U, 0);
    can2_mailboxes_free(); chassis_port_supercap(85, 30, true, true); assert(submitted[2][0] == 0x83);
    finish(&hcan2, supercap_enable_tx.mailbox == CAN_TX_MAILBOX0 ? 0U : supercap_enable_tx.mailbox == CAN_TX_MAILBOX1 ? 1U : 2U, CAN_TSR_TXOK0);
    host_can2.TSR |= 7U << 26; chassis_port_supercap(85, 30, true, true); assert(submitted[3][0] == 0x81);
    assert(submit_count == 4);
    puts("CAN 电容指令: 首帧未确认时离线中止，重连后完成唯一一次成功重启通过");
}
static void test_cap_protocol(void)
{
    devices_reset(); supercap_data_t data; uint8_t bytes[8];
    /* 完整 uint16 量程逐码验证，不把可表示的 767.984375 W 裁成 768 W。 */
    for (uint32_t raw = 0; raw <= UINT16_MAX; raw++)
    {
        const uint16_t referee = UINT16_MAX - raw;
        bytes[0] = (uint8_t)raw;
        bytes[1] = (uint8_t)raw; bytes[2] = (uint8_t)(raw >> 8);
        bytes[3] = (uint8_t)referee; bytes[4] = (uint8_t)(referee >> 8);
        bytes[5] = 0x34; bytes[6] = 0x12; bytes[7] = (uint8_t)raw;
        clock_tick = raw;
        receive(2, SUPER_CAPACITOR_RX_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
        supercap_get_data(&data);
        assert(data.online);
        assert(data.chassis_power_w == (float)raw / 64.0f - 256.0f);
        assert(data.referee_power_w == (float)referee / 64.0f - 256.0f);
        assert(data.chassis_limit_w == 0x1234 && data.cap_energy == (uint8_t)raw);
        assert(data.status_code == (uint8_t)raw && data.error == (((uint8_t)raw & SUPERCAP_ERROR_MASK) != 0));
        assert(data.output_on == (((uint8_t)raw & SUPERCAP_OUTPUT_AB) != 0));
    }
    const supercap_data_t saved = data;
    memset(bytes, 0, sizeof(bytes)); clock_tick++;
    for (unsigned length = 0; length < 16; length++)
    {
        if (length != 8) receive(2, SUPER_CAPACITOR_RX_ID, CAN_ID_STD, CAN_RTR_DATA, length, bytes);
    }
    receive(1, SUPER_CAPACITOR_RX_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    receive(2, SUPER_CAPACITOR_RX_ID, CAN_ID_EXT, CAN_RTR_DATA, 8, bytes);
    receive(2, SUPER_CAPACITOR_RX_ID, CAN_ID_STD, CAN_RTR_REMOTE, 8, bytes);
    supercap_get_data(&data); assert(memcmp(&saved, &data, sizeof(data)) == 0);
    clock_tick = last_rx_tick + 100; supercap_get_data(&data); assert(data.online);
    clock_tick++; supercap_get_data(&data); assert(!data.online);
    status_bytes(bytes, 80.5f, 0xC0, 200); bytes[5] = 0xcd; bytes[6] = 0xab;
    receive(2, SUPERCAP_LEGACY_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    supercap_get_data(&data);
    assert(!data.online && data.legacy_seen && data.chassis_power_w == saved.chassis_power_w);
    assert(data.referee_power_w == saved.referee_power_w && data.chassis_limit_w == saved.chassis_limit_w);
    receive(2, SUPER_CAPACITOR_RX_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    supercap_get_data(&data);
    assert(data.online && !data.legacy_seen && !data.error && data.output_on && data.referee_power_w == 0.0f);
    assert(data.chassis_power_w == 80.5f && data.chassis_limit_w == 0xabcd && data.cap_energy == 200);
    /* 逐个标志验证位置；保留位清零，比例与功率/能量按线格式完整发送。 */
    for (unsigned flags = 0; flags < 256; flags++)
    {
        memset(bytes, 0xaa, sizeof(bytes));
        supercap_build_cmd(bytes, 0x1234, 0x5678, (uint8_t)flags, 255);
        assert(bytes[0] == (flags & 0xe3));
        assert(bytes[1] == 0x34 && bytes[2] == 0x12 && bytes[3] == 0x78 && bytes[4] == 0x56);
        assert(bytes[5] == 255 && bytes[6] == 0 && bytes[7] == 0);
    }
    supercap_build_cmd(bytes, UINT16_MAX, UINT16_MAX, 0, 0);
    assert(bytes[0] == 0 && bytes[1] == 255 && bytes[2] == 255 && bytes[3] == 255 && bytes[4] == 255);
    supercap_build_enable(bytes); assert(bytes[0] == 0x83);
    for (unsigned i = 1; i < 8; i++) assert(bytes[i] == 0);
    /* 阶段三：晚启动或重启后退回 0x051 的板端触发有界 0x80 新版协商，无节点或非法 0x051 不发帧。 */
    devices_reset(); chassis_port_supercap(100, 30, false, false); assert(submit_count == 1 && submitted[0][0] == 0x80);
    clock_tick = 500; mailboxes_free();
    chassis_port_supercap(100, 30, false, false); assert(submit_count == 1);
    /* 非法 0x051（CAN1、非8字节、扩展帧、远程帧）均不得触发协商。 */
    receive(1, SUPERCAP_LEGACY_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    receive(2, SUPERCAP_LEGACY_ID, CAN_ID_STD, CAN_RTR_DATA, 7, bytes);
    receive(2, SUPERCAP_LEGACY_ID, CAN_ID_EXT, CAN_RTR_DATA, 8, bytes);
    receive(2, SUPERCAP_LEGACY_ID, CAN_ID_STD, CAN_RTR_REMOTE, 8, bytes);
    supercap_get_data(&data); assert(!data.online && !data.legacy_seen);
    chassis_port_supercap(100, 30, data.online, false); assert(submit_count == 1);
    /* 60 s 后板端晚启动发出合法 0x051：仍不判 online，但触发 0x80 协商帧。 */
    clock_tick = 60000;
    receive(2, SUPERCAP_LEGACY_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    supercap_get_data(&data); assert(!data.online && data.legacy_seen);
    chassis_port_supercap(100, 30, data.online, false);
    assert(submit_count == 2 && submitted[1][0] == 0x80 && submitted[1][1] == 100 && submitted[1][3] == 30);
    /* 0x051 消失超过 100 ms 后自动停发，避免无节点时持续报错。 */
    clock_tick = 60101; mailboxes_free();
    supercap_get_data(&data); assert(!data.online && !data.legacy_seen);
    chassis_port_supercap(100, 30, data.online, false); assert(submit_count == 2);
    /* 再次收到 0x051 -> 协商切到 0x052（0x40 无错 AB 关）-> 发送唯一一次 0x83 重启。 */
    clock_tick = 60200;
    receive(2, SUPERCAP_LEGACY_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    supercap_get_data(&data); assert(!data.online && data.legacy_seen);
    chassis_port_supercap(100, 30, data.online, false); assert(submit_count == 3 && submitted[2][0] == 0x80);
    status_bytes(bytes, 0, 0x40, 200);
    receive(2, SUPER_CAPACITOR_RX_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    supercap_get_data(&data); assert(data.online && !data.legacy_seen && !data.error && !data.output_on);
    mailboxes_free();
    chassis_port_supercap(100, 30, data.online, !data.error); assert(submit_count == 4 && submitted[3][0] == 0x83);
    /* 模拟 0x83 TXOK 后板端重启超过 700 ms，重启后恢复默认 0x051；应协商回 0x052 并只发 0x81，不再重启。 */
    finish(&hcan2, supercap_enable_tx.mailbox == CAN_TX_MAILBOX0 ? 0U : supercap_enable_tx.mailbox == CAN_TX_MAILBOX1 ? 1U : 2U, CAN_TSR_TXOK0);
    host_can2.TSR |= 7U << 26;
    clock_tick = 60350; /* 0x052 已过期，离线分支须锁存 TXOK 完成的 supercap_enable_sent。 */
    supercap_get_data(&data); assert(!data.online);
    chassis_port_supercap(100, 30, data.online, false);
    assert(supercap_enable_sent && submit_count == 5 && submitted[4][0] == 0x80);
    clock_tick = 61000; mailboxes_free(); /* 已超 500 ms 探测窗，板端此时完成复位并重发 0x051。 */
    receive(2, SUPERCAP_LEGACY_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    supercap_get_data(&data); assert(!data.online && data.legacy_seen);
    chassis_port_supercap(100, 30, data.online, false); assert(submit_count == 6 && submitted[5][0] == 0x80);
    status_bytes(bytes, 10.0f, 0xC0, 200);
    receive(2, SUPER_CAPACITOR_RX_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    supercap_get_data(&data); assert(data.online && !data.legacy_seen && !data.error && data.output_on);
    mailboxes_free();
    chassis_port_supercap(100, 30, data.online, !data.error); assert(submit_count == 7 && submitted[6][0] == 0x81);
    for (unsigned i = 0; i < submit_count; i++) if (i != 3) assert((submitted[i][0] & SUPERCAP_RESTART) == 0);
    puts("超电新版协商: 晚启动/重启后0x051触发有界0x80协商、消失100ms停发、非法0x051拒绝及切回0x052后仅发0x81通过");
    clock_tick = UINT32_MAX - 10;
    receive(2, SUPERCAP_LEGACY_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    clock_tick = 89; supercap_get_data(&data); assert(!data.online && data.legacy_seen);
    clock_tick = 90; supercap_get_data(&data); assert(!data.online && !data.legacy_seen);
    clock_tick = UINT32_MAX - 10;
    receive(2, SUPER_CAPACITOR_RX_ID, CAN_ID_STD, CAN_RTR_DATA, 8, bytes);
    clock_tick = 89; supercap_get_data(&data); assert(data.online);
    clock_tick = 90; supercap_get_data(&data); assert(!data.online);
    assert(critical_depth == 0);
    puts("CAN 超电协议: 0x052两路功率全量程、状态位(错误/AB输出)、0x051有界协商且不覆盖数据、命令位/比例/保留字节、超时/回绕通过");
}
static void test_board_tx(void)
{
    devices_reset();
    memset(&gimbal_active, 0, sizeof(gimbal_active)); gimbal_active_tick = 0;
    can_send_gimbal(); assert(submitted_ids[0] == CAN_COMMUN_GIMBAL_ACTIVE_ID);
    for (unsigned i = 0; i < 8; i++) assert(submitted[0][i] == 0);
    gimbal_active_t active = {2, 1, 1.0f, 0.5f}; can_update_gimbal(&active);
    clock_tick = 200; mailboxes_free(); can_send_gimbal();
    assert(submitted[1][0] == 2 && submitted[1][1] == 1);
    clock_tick = 201; mailboxes_free(); can_send_gimbal();
    for (unsigned i = 0; i < 8; i++) assert(submitted[2][i] == 0);
    mailboxes_free(); can_send_radar(151, 1.0f, true);
    assert(submitted_ids[3] == CAN_COMMUN_RADAR_ID && submitted[3][4] == 1);
    int16_t yaw; uint16_t age; memcpy(&yaw, submitted[3], 2); memcpy(&age, submitted[3] + 2, 2);
    assert(yaw == 10000 && age == 50);
    mailboxes_free(); can_send_radar(151, NAN, true);
    memcpy(&age, submitted[4] + 2, 2); assert(submitted[4][4] == 0 && age == 65535);
    mailboxes_free(); can_send_radar(151, 1, false); assert(submitted[5][4] == 0);
    clock_tick = 70000; mailboxes_free(); can_send_radar(1, 7.0f, true);
    memcpy(&yaw, submitted[6], 2); memcpy(&age, submitted[6] + 2, 2);
    assert(age == 65534 && yaw > -31416 && yaw <= 31416);
    clock_tick = 0; mailboxes_free(); can_send_radar(1, 1, true);
    memcpy(&age, submitted[7] + 2, 2); assert(age == 65535);
    host_can2.TSR = 0; can_send_gimbal(); can_send_radar(0, 1, true); assert(submit_count == 8);
    host_can2.ESR = CAN_ESR_BOFF; mailboxes_free(); can_send_gimbal(); can_send_radar(0, 1, true); assert(submit_count == 8);
    host_can2.ESR = 0; can_send_radar(0, 2, true); assert(submit_count == 9);
    puts("CAN 板间发送: 云台安全默认200/201ms、雷达角度/年龄/有效性、忙与bus-off丢本拍且恢复只发新值通过");
}
static void test_enable_loss(void)
{
    devices_reset(); chassis_port_supercap(85, 30, true, true);
    assert(submit_count == 1 && submitted[0][0] == 0x83);
    /* 0x83 只进邮箱，尚未上总线；模拟发送错误，板子仍能持续上报在线。 */
    finish(&hcan2, 0, CAN_TSR_TERR0);
    chassis_port_supercap(85, 30, true, true);
    fprintf(stderr, "电容首次使能帧发送失败后: 后续命令=0x%02x，预期重新提交0x83；enable_sent=%u\n", submitted[1][0], supercap_enable_sent);
    assert(submitted[1][0] == 0x83);
}
int main(int argc, char **argv)
{
    if (argc > 1 && strcmp(argv[1], "enable-loss") == 0) { test_enable_loss(); return 0; }
    regression_main(); test_bus_isolation(); test_start_stop(); test_motors(); test_cap_gimbal(); test_cap_commands(); test_cap_protocol(); test_board_tx(); test_enable_loss();
    assert(scheduler_lock == 0 && critical_depth == 0); return 0;
}
'''
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--case", choices=("normal", "enable-loss"), default="normal")
args = parser.parse_args()
with tempfile.TemporaryDirectory(prefix="sentry-can-devices-") as tmp:
    directory = Path(tmp)
    (directory / "can.h").write_text(base["can_stub"])
    (directory / "main.h").write_text('#include "can.h"\n')
    (directory / "test.c").write_text(source)
    includes = [directory] + [ROOT / path for path in (
        "user/control/can", "user/control/commun", "user/module/remote", "user/task/commun_task",
        "user/module/motor", "user/module/supercapacitor", "user/control/chassis", "user/algorithm/angle")]
    command = ["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=undefined", "-fno-sanitize-recover=all", "-g"]
    command += [arg for path in includes for arg in ("-I", str(path))]
    command += [str(directory / "test.c"), "-lm", "-o", str(directory / "test")]
    subprocess.run(command, check=True)
    subprocess.run([str(directory / "test"), args.case], check=True)
