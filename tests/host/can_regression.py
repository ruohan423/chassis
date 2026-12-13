#!/usr/bin/env python3
"""提取当前 CAN 实现做主机回归；不证明硬件时序、总线电气或上板行为。"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def extract(path, name):
    text = (ROOT / path).read_text()
    start = re.search(r"^.*\b" + name + r"\([^;]*?\)\n\{", text, re.M).start()
    end = text.index("{", start) + 1
    depth = 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end] + "\n"


can_stub = r'''
#ifndef HOST_CAN_H
#define HOST_CAN_H
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
typedef struct { uint32_t TSR, ESR; } CAN_TypeDef;
typedef struct { CAN_TypeDef *Instance; unsigned State; } CAN_HandleTypeDef;
typedef struct { uint32_t StdId, ExtId, IDE, RTR, DLC, TransmitGlobalTime; } CAN_TxHeaderTypeDef;
typedef CAN_TxHeaderTypeDef CAN_RxHeaderTypeDef;
typedef struct { uint32_t FilterMode, FilterScale, FilterIdHigh, FilterIdLow, FilterMaskIdHigh,
FilterMaskIdLow, SlaveStartFilterBank, FilterBank, FilterFIFOAssignment, FilterActivation; } CAN_FilterTypeDef;
extern CAN_TypeDef host_can1, host_can2;
extern CAN_HandleTypeDef hcan1, hcan2;
#define CAN1 (&host_can1)
#define CAN2 (&host_can2)
#define CAN_TSR_RQCP0 1U
#define CAN_TSR_TXOK0 2U
#define CAN_TSR_ALST0 4U
#define CAN_TSR_TERR0 8U
#define CAN_TSR_TME0 (1U << 26)
#define CAN_ESR_BOFF 4U
#define CAN_TX_MAILBOX0 1U
#define CAN_TX_MAILBOX1 2U
#define CAN_TX_MAILBOX2 4U
#define CAN_RTR_DATA 0U
#define CAN_RTR_REMOTE 2U
#define CAN_ID_STD 0U
#define CAN_ID_EXT 4U
#define HAL_CAN_STATE_LISTENING 2U
#define CAN_FILTERMODE_IDMASK 0U
#define CAN_FILTERSCALE_32BIT 0U
#define CAN_FILTER_FIFO0 0U
#define CAN_FILTER_FIFO1 1U
#define CAN_RX_FIFO0 0U
#define CAN_RX_FIFO1 1U
#define CAN_IT_RX_FIFO0_MSG_PENDING 2U
#define CAN_IT_RX_FIFO1_MSG_PENDING 16U
#define ENABLE 1U
#define DISABLE 0U
#define __HAL_CAN_DISABLE_IT(h,n) ((void)(h), (void)(n))
#endif
'''

common = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <setjmp.h>
#include "user_can.h"
#include "can_commun.h"
#include "remote.h"
#include "cancom_task.h"
CAN_TypeDef host_can1, host_can2;
CAN_HandleTypeDef hcan1 = {CAN1, HAL_CAN_STATE_LISTENING};
CAN_HandleTypeDef hcan2 = {CAN2, HAL_CAN_STATE_LISTENING};
static uint32_t clock_tick;
static int32_t scheduler_lock;
static unsigned submit_count, abort_count, rx_calls;
static uint8_t submitted[32][8];
static uint32_t submitted_ids[32];
static int race_finish = -1;
static bool hal_fail, init_fail, watch_expired;
static CAN_RxHeaderTypeDef rx_header;
static unsigned rx_remaining;
static int32_t osKernelLock(void) { int32_t old = scheduler_lock; scheduler_lock = 1; return old; }
static int32_t osKernelRestoreLock(int32_t old) { assert(old == 0); scheduler_lock = old; return 0; }
static uint32_t osKernelGetTickCount(void) { return clock_tick; }
static unsigned HAL_CAN_GetState(CAN_HandleTypeDef *h) { return h->State; }
static void finish(CAN_HandleTypeDef *h, unsigned i, uint32_t result)
{
    h->Instance->TSR &= ~(15U << (8U * i));
    h->Instance->TSR |= (CAN_TSR_TME0 << i) | ((CAN_TSR_RQCP0 | result) << (8U * i));
}
static uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h)
{
    unsigned n = 0;
    for (unsigned i = 0; i < 3; i++) n += !!(h->Instance->TSR & (CAN_TSR_TME0 << i));
    return n;
}
static HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, const CAN_TxHeaderTypeDef *header,
                                             const uint8_t *data, uint32_t *mailbox)
{
    assert(scheduler_lock == 1 && header->DLC <= 8);
    if (header->StdId == 0x200U) assert(h == &hcan1);
    if (header->StdId == 0x61U || (header->StdId >= 0x311U && header->StdId <= 0x314U)) assert(h == &hcan2);
    if (hal_fail) return HAL_ERROR;
    if (race_finish >= 0) { finish(h, (unsigned)race_finish, CAN_TSR_TXOK0); race_finish = -1; }
    for (unsigned i = 0; i < 3; i++)
    {
        if (!(h->Instance->TSR & (CAN_TSR_TME0 << i))) continue;
        h->Instance->TSR &= ~((CAN_TSR_TME0 << i) | (15U << (8U * i)));
        *mailbox = 1U << i;
        assert(submit_count < 32);
        memcpy(submitted[submit_count], data, 8);
        submitted_ids[submit_count++] = header->StdId;
        return HAL_OK;
    }
    return HAL_ERROR;
}
static HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *h, uint32_t mailbox)
{
    (void)h; (void)mailbox; abort_count++;
    return HAL_OK; /* 仅请求，不模拟立刻完成。 */
}
static HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *h)
{
    if (init_fail) return HAL_ERROR;
    h->State = 1; h->Instance->ESR = 0; h->Instance->TSR = 7U << 26;
    return HAL_OK;
}
static HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h, const CAN_FilterTypeDef *f)
{ (void)h; (void)f; return HAL_OK; }
static HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *h) { h->State = HAL_CAN_STATE_LISTENING; return HAL_OK; }
static HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *h) { h->State = 1; return HAL_OK; }
static HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h, uint32_t n)
{ (void)h; assert(n == CAN_IT_RX_FIFO0_MSG_PENDING || n == CAN_IT_RX_FIFO1_MSG_PENDING); return HAL_OK; }
static uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *h, uint32_t fifo)
{ (void)h; (void)fifo; return rx_remaining; }
static HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h, uint32_t fifo,
                                             CAN_RxHeaderTypeDef *header, uint8_t *data)
{ (void)h; (void)fifo; *header = rx_header; memset(data, 0xAA, 8); rx_remaining--; return HAL_OK; }
static void rx_callback(CAN_HandleTypeDef *h, const user_can_frame_t *f)
{ (void)h; assert(f->length <= 8); rx_calls++; }
#define WATCH_REMOTE 0U
static bool watchdog_is_expired(unsigned source) { assert(source == WATCH_REMOTE); return watch_expired; }
RC_Ctl_t rc_data;
#define JUDGE_DATA_ROBOT_STATUS 0U
static struct { uint32_t valid_mask; struct { uint16_t robot_id; } robot_status; } judge_data;
static user_can_tx_t remote_tx;
static bool remote_pending;
static uint8_t remote_attempts;
static uint32_t remote_tx_tick;
static uint16_t judge_robot_id;
static bool judge_robot_id_valid;
'''

can_path = "user/control/can/user_can.c"
comm_path = "user/control/commun/can_commun.c"
task_path = "user/task/commun_task/cancom_task.c"
can_text = (ROOT / can_path).read_text()
comm_text = (ROOT / comm_path).read_text()
task_text = (ROOT / task_path).read_text()
# 轮询依赖 TX 通知保持关闭；遥控源先发布数据和新鲜度，再发布事件。
assert "CAN_IT_TX_MAILBOX_EMPTY" not in can_text
remote_text = (ROOT / "user/task/remote_task/remote_task.c").read_text()
assert remote_text.index("remote_rx(frame);") < remote_text.index("watchdog_control_feed(WATCH_REMOTE);") < remote_text.index("CanCom_NotifyRemote();", remote_text.index("remote_rx(frame);"))
assert remote_text.count("watchdog_control_feed(WATCH_REMOTE);") == 1

source = common + can_text[can_text.index("static can_rx_cb_t"):can_text.index("static void collect_tx")]
source += "\n".join(re.findall(r"^#define CAN_REMOTE_.*$", comm_text, re.M)) + "\n"
for name in ("collect_tx", "configure_filter", "process_received_frames", "user_can_start",
             "user_can_send", "user_can_submit", "user_can_poll", "user_can_abort"):
    source += extract(can_path, name)
source += extract(comm_path, "can_send_remote")
source += r'''
static void neutral(void) { rc_data.rc = (Remote){1024, 1024, 1024, 1024, 1, 1}; }
static void reset(void)
{
    memset(can_tx, 0, sizeof(can_tx));
    memset(&remote_tx, 0, sizeof(remote_tx));
    remote_pending = false; remote_attempts = 0; remote_tx_tick = 0;
    clock_tick = 0; scheduler_lock = 0; watch_expired = false; hal_fail = false; init_fail = false;
    submit_count = abort_count = rx_calls = 0; race_finish = -1;
    host_can1 = (CAN_TypeDef){7U << 26, 0}; host_can2 = host_can1;
    hcan1.State = hcan2.State = HAL_CAN_STATE_LISTENING; neutral();
}
static int ch0(unsigned packet) { return submitted[packet][0] | ((submitted[packet][1] & 7U) << 8); }
static void test_senders(void)
{
    reset(); host_can2.TSR = 0; rc_data.rc.ch0 = 1200; can_send_remote(true);
    assert(submit_count == 0 && remote_tx.state == USER_CAN_TX_WAITING);
    rc_data.rc.s2 = 2; host_can2.TSR = 7U << 26; can_send_remote(true);
    assert(submit_count == 1 && ((submitted[0][5] >> 4) & 3U) == 2);
    reset(); rc_data.rc.ch0 = 1200; can_send_remote(true);
    assert(submit_count == 1 && remote_tx.state == USER_CAN_TX_SUBMITTED);
    rc_data.rc.s2 = 2; can_send_remote(true);
    assert(submit_count == 1 && remote_pending && remote_tx.state == USER_CAN_TX_ABORTING);
    can_send_remote(false); assert(submit_count == 1); /* 中止还没有完成。 */
    finish(&hcan2, 0, 0); can_send_remote(false);
    assert(submit_count == 2 && ((submitted[1][5] >> 4) & 3U) == 2);
    finish(&hcan2, 0, CAN_TSR_TXOK0); can_send_remote(false);
    assert(remote_tx.state == USER_CAN_TX_COMPLETE && submit_count == 2);
    reset(); can_send_remote(true); finish(&hcan2, 0, CAN_TSR_TERR0); can_send_remote(false);
    assert(submit_count == 2); finish(&hcan2, 0, CAN_TSR_ALST0); can_send_remote(false);
    for (unsigned i = 0; i < 10; i++) can_send_remote(false);
    assert(submit_count == 2 && remote_tx.state == USER_CAN_TX_FAILED);
    can_send_remote(true); assert(submit_count == 3); /* 新通知重置预算。 */
    reset(); host_can2.TSR = 0; can_send_remote(true); can_send_remote(false);
    host_can2.TSR = 7U << 26; can_send_remote(false);
    assert(submit_count == 0 && !remote_pending && remote_tx.state == USER_CAN_TX_FAILED);
    can_send_remote(true); assert(submit_count == 1); /* 邮箱忙同样有界。 */
    reset(); hal_fail = true; can_send_remote(true); can_send_remote(false);
    assert(remote_attempts == 2 && remote_tx.state == USER_CAN_TX_FAILED);
    hal_fail = false; can_send_remote(false); assert(submit_count == 0);
    can_send_remote(true); assert(submit_count == 1);
    reset(); hcan2.State = 1; rc_data.rc.ch0 = 1200; can_send_remote(true);
    for (unsigned i = 0; i < 10; i++) can_send_remote(false);
    assert(remote_pending && remote_attempts == 0 && submit_count == 0);
    hcan2.State = HAL_CAN_STATE_LISTENING; can_send_remote(false); assert(ch0(0) == 1200);
    reset(); hcan2.State = 1; rc_data.rc.ch0 = 1200; can_send_remote(true);
    hcan2.State = HAL_CAN_STATE_LISTENING; watch_expired = true; can_send_remote(false);
    assert(submit_count == 0); neutral(); can_send_remote(true); assert(ch0(0) == 1024);
    reset(); can_send_remote(true); clock_tick = UINT32_MAX - 10U; remote_tx_tick = clock_tick;
    clock_tick = 89; can_send_remote(false); assert(remote_tx.state == USER_CAN_TX_ABORTING);
    puts("CAN 遥控: 最新状态、停止替代、有界重试、离线保留、过期拒绝、中立交接及 tick 环绕通过");
}
static void test_owners(void)
{
    uint8_t data[8] = {0}; user_can_tx_t tx = {0};
    reset(); assert(user_can_submit(&hcan1, 1, data, 7, &tx) == HAL_OK);
    assert(tx.state == USER_CAN_TX_SUBMITTED && submitted[0][7] == 0);
    finish(&hcan1, 0, CAN_TSR_TXOK0);
    assert(user_can_send(&hcan1, 2, data, 8) == HAL_OK && tx.state == USER_CAN_TX_COMPLETE);
    reset(); memset(&tx, 0, sizeof(tx)); user_can_submit(&hcan1, 1, data, 8, &tx);
    race_finish = 0; user_can_send(&hcan1, 2, data, 8);
    assert(tx.state == USER_CAN_TX_FAILED && can_tx[0][0] == NULL);
    finish(&hcan1, 0, CAN_TSR_TXOK0); user_can_poll(&hcan1, &tx);
    assert(tx.state == USER_CAN_TX_FAILED); /* 新帧完成不得冒充旧帧完成。 */
    reset(); memset(&tx, 0, sizeof(tx)); user_can_submit(&hcan1, 1, data, 8, &tx);
    user_can_tx_t next = {0}; race_finish = 0;
    assert(user_can_submit(&hcan1, 2, data, 8, &next) == HAL_OK);
    assert(tx.state == USER_CAN_TX_FAILED && next.state == USER_CAN_TX_SUBMITTED && can_tx[0][0] == &next);
    finish(&hcan1, 0, CAN_TSR_TXOK0); user_can_poll(&hcan1, &next);
    assert(next.state == USER_CAN_TX_COMPLETE && tx.state == USER_CAN_TX_FAILED);
    reset(); memset(&tx, 0, sizeof(tx)); user_can_submit(&hcan1, 1, data, 8, &tx);
    assert(user_can_send(&hcan1, 2, data, 8) == HAL_OK && can_tx[0][0] == &tx);
    finish(&hcan1, 1, CAN_TSR_TXOK0); user_can_poll(&hcan1, &tx);
    assert(tx.state == USER_CAN_TX_SUBMITTED);
    hcan1.Instance->ESR = CAN_ESR_BOFF; assert(user_can_start(&hcan1));
    assert(tx.state == USER_CAN_TX_FAILED && can_tx[0][0] == NULL);
    puts("CAN 邮箱: 提交/完成分离、其他邮箱隔离、复用竞态保守失败及重启失效通过");
}
static void test_rx(void)
{
    reset(); can1_rx_cb = rx_callback; can2_rx_cb = rx_callback;
    for (unsigned bus = 0; bus < 2; bus++)
    {
        CAN_HandleTypeDef h = {bus == 0 ? CAN1 : CAN2, HAL_CAN_STATE_LISTENING};
        for (unsigned rtr = 0; rtr < 2; rtr++)
            for (unsigned length = 0; length < 16; length++)
            {
                unsigned before = rx_calls;
                rx_header = (CAN_RxHeaderTypeDef){.StdId = 0x320, .RTR = rtr ? CAN_RTR_REMOTE : CAN_RTR_DATA, .DLC = length};
                rx_remaining = 1; process_received_frames(&h, bus);
                assert(rx_calls == before + (!rtr && length <= 8));
            }
    }
    puts("CAN RX: 两总线 RTR 与 DLC 0..15 入口校验通过");
}
'''
source += "\n".join(re.findall(r"^#define CANCOM_.*$", task_text, re.M)) + "\n"
source += r'''
typedef void *osThreadId_t;
#define osFlagsError 0x80000000U
#define osFlagsWaitAny 0U
static osThreadId_t cancom_task_id;
static jmp_buf task_exit;
static unsigned task_step, task_case;
static osThreadId_t osThreadGetId(void) { return (void *)1; }
bool can_commun_init(void) { return user_can_start(&hcan2); }
void can_send_imu(void) {}
void can_send_gimbal(void) {}
void can_send_radar(uint32_t t, float y, bool v) { (void)t; (void)y; (void)v; }
typedef struct { uint32_t timestamp, seq; float yaw_rad; bool valid; } uart_radar_obs_t;
static bool uart_read_radar(uart_radar_obs_t *obs) { (void)obs; return false; }
static uint32_t osThreadFlagsWait(uint32_t mask, uint32_t option, uint32_t timeout)
{
    assert(mask == CANCOM_WAIT_FLAGS && option == osFlagsWaitAny && timeout <= 100);
    task_step++;
    if (task_step == 1)
    {
        clock_tick = 1; rc_data.rc.ch0 = 1200;
        assert(submit_count == 0); return CANCOM_TASK_REMOTE_FRAME_FLAG;
    }
    if (task_step == 2)
    {
        assert(submit_count == 0); clock_tick = 100; init_fail = false;
        watch_expired = task_case != 0;
        if (task_case == 2) neutral();
        return osFlagsError | 2U; /* 不能把错误低位当成新事件。 */
    }
    assert(submit_count == (task_case == 1 ? 0U : 1U));
    if (task_case == 0) assert(ch0(0) == 1200);
    if (task_case == 2) assert(ch0(0) == 1024);
    longjmp(task_exit, 1);
}
'''
source += extract(task_path, "CanCom_Task")
source += r'''
int main(void)
{
    test_senders(); test_owners(); test_rx();
    for (task_case = 0; task_case < 3; task_case++)
    {
        reset(); hcan2.State = 1; init_fail = true; task_step = 0;
        if (setjmp(task_exit) == 0) CanCom_Task(NULL);
        assert(scheduler_lock == 0);
    }
    puts("CAN 任务: 未启动事件保留、无新通知恢复、过期运动拒绝/中立停止交接通过");
}
'''

if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="sentry-can-host-") as tmp:
        directory = Path(tmp)
        (directory / "can.h").write_text(can_stub)
        (directory / "test.c").write_text(source)
        command = ["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=undefined", "-g",
                   "-I", str(directory), "-I", str(ROOT / "user/control/can"),
                   "-I", str(ROOT / "user/control/commun"), "-I", str(ROOT / "user/module/remote"),
                   "-I", str(ROOT / "user/task/commun_task"), str(directory / "test.c"),
                   "-o", str(directory / "test")]
        subprocess.run(command, check=True)
        subprocess.run([str(directory / "test")], check=True)
