#include "user_can.h"

#include <string.h>

#include "cmsis_os2.h"

static can_rx_cb_t can1_rx_cb;
static can_rx_cb_t can2_rx_cb;
static user_can_tx_t *can_tx[2][3];

static void collect_tx(CAN_HandleTypeDef *handle)
{
    const uint32_t status = handle->Instance->TSR;
    user_can_tx_t **owners = can_tx[handle->Instance == CAN1 ? 0U : 1U];
    for (uint32_t index = 0U; index < 3U; index++)
    {
        if (owners[index] != NULL && (status & (CAN_TSR_TME0 << index)) != 0U)
        {
            /* 未启用 TX 通知，HAL RX IRQ 不清 RQCP；复用邮箱前固定本次硬件结果。 */
            owners[index]->state = (status & ((CAN_TSR_RQCP0 | CAN_TSR_TXOK0) << (index * 8U)))
                == ((CAN_TSR_RQCP0 | CAN_TSR_TXOK0) << (index * 8U))
                ? USER_CAN_TX_COMPLETE : USER_CAN_TX_FAILED;
            owners[index] = NULL;
        }
    }
}

static bool configure_filter(CAN_HandleTypeDef *handle)
{
    CAN_FilterTypeDef filter = {0};

    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = 0U;
    filter.FilterIdLow = 0U;
    filter.FilterMaskIdHigh = 0U;
    filter.FilterMaskIdLow = 0U;
    filter.SlaveStartFilterBank = 14U;
    filter.FilterBank = handle->Instance == CAN1 ? 0U : 14U;
    filter.FilterFIFOAssignment = handle->Instance == CAN1 ? CAN_FILTER_FIFO0 : CAN_FILTER_FIFO1;
    filter.FilterActivation = ENABLE;

    const int32_t previous_lock = osKernelLock();
    if (previous_lock < 0)
    {
        return false;
    }
    const bool configured = HAL_CAN_ConfigFilter(handle, &filter) == HAL_OK;
    if (previous_lock == 0)
    {
        (void)osKernelRestoreLock(previous_lock);
    }
    return configured;
}

static void process_received_frames(CAN_HandleTypeDef *handle, uint32_t fifo)
{
    while (HAL_CAN_GetRxFifoFillLevel(handle, fifo) > 0U)
    {
        CAN_RxHeaderTypeDef header = {0};
        user_can_frame_t frame = {0};

        if (HAL_CAN_GetRxMessage(handle, fifo, &header, frame.data) != HAL_OK){return;}
        if (header.RTR != CAN_RTR_DATA || header.DLC > USER_CAN_DATA_LENGTH)
        {
            continue;
        }

        frame.extended = header.IDE == CAN_ID_EXT;
        frame.id = frame.extended ? header.ExtId : header.StdId;
        frame.length = (uint8_t)header.DLC;

        if (handle->Instance == CAN1 && can1_rx_cb != NULL) can1_rx_cb(handle, &frame);
        else if (handle->Instance == CAN2 && can2_rx_cb != NULL) can2_rx_cb(handle, &frame);
    }
}

bool user_can_start(CAN_HandleTypeDef *handle)
{
    const uint32_t notification = handle->Instance == CAN1 ? CAN_IT_RX_FIFO0_MSG_PENDING : CAN_IT_RX_FIFO1_MSG_PENDING;

    if (HAL_CAN_GetState(handle) == HAL_CAN_STATE_LISTENING && (handle->Instance->ESR & CAN_ESR_BOFF) == 0U){return true;}

    /* 先关接收中断：启动失败时句柄停在 ERROR 无法读空 FIFO，开着中断会反复触发。 */
    __HAL_CAN_DISABLE_IT(handle, notification);
    /* 重初始化退出 ERROR/bus-off，并中止邮箱中滞留的旧帧；旧提交不能冒充完成。 */
    const int32_t previous_lock = osKernelLock();
    if (previous_lock < 0)
    {
        return false;
    }
    user_can_tx_t **owners = can_tx[handle->Instance == CAN1 ? 0U : 1U];
    for (uint32_t index = 0U; index < 3U; index++)
    {
        if (owners[index] != NULL)
        {
            owners[index]->state = USER_CAN_TX_FAILED;
            owners[index] = NULL;
        }
    }
    if (previous_lock == 0)
    {
        (void)osKernelRestoreLock(previous_lock);
    }
    if (HAL_CAN_Init(handle) != HAL_OK){return false;}
    (void)HAL_CAN_AbortTxRequest(handle, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    if (!configure_filter(handle) || HAL_CAN_Start(handle) != HAL_OK){return false;}

    if (HAL_CAN_ActivateNotification(handle, notification) != HAL_OK)
    {
        (void)HAL_CAN_Stop(handle);
        return false;
    }
    return true;
}

bool user_can_stop(CAN_HandleTypeDef *handle)
{
    if (HAL_CAN_GetState(handle) != HAL_CAN_STATE_LISTENING){return true;}
    const uint32_t notification = handle->Instance == CAN1
        ? CAN_IT_RX_FIFO0_MSG_PENDING : CAN_IT_RX_FIFO1_MSG_PENDING;
    if (HAL_CAN_DeactivateNotification(handle, notification) != HAL_OK
        || HAL_CAN_Stop(handle) != HAL_OK)
    {
        return false;
    }

    return true;
}

void user_can_callback(CAN_HandleTypeDef *handle, can_rx_cb_t cb)
{
    if (handle->Instance == CAN1)
    {
        can1_rx_cb = cb;
    }
    else if (handle->Instance == CAN2)
    {
        can2_rx_cb = cb;
    }
}

HAL_StatusTypeDef user_can_send(CAN_HandleTypeDef *handle, uint32_t standard_id, const uint8_t *data, uint8_t length)
{
    return user_can_submit(handle, standard_id, data, length, NULL);
}

HAL_StatusTypeDef user_can_submit(CAN_HandleTypeDef *handle, uint32_t standard_id,
                                  const uint8_t *data, uint8_t length, user_can_tx_t *tx)
{
    CAN_TxHeaderTypeDef header = {
        .StdId = standard_id,
        .ExtId = 0U,
        .IDE = CAN_ID_STD,
        .RTR = CAN_RTR_DATA,
        .DLC = length,
        .TransmitGlobalTime = DISABLE,
    };
    uint8_t payload[USER_CAN_DATA_LENGTH] = {0};
    uint32_t mailbox;

    if (handle == NULL || data == NULL || standard_id > 0x7FFU || length > USER_CAN_DATA_LENGTH){return HAL_ERROR;}
    if (HAL_CAN_GetState(handle) != HAL_CAN_STATE_LISTENING || (handle->Instance->ESR & CAN_ESR_BOFF) != 0U){return HAL_ERROR;}

    /* 多任务共用 CAN2 发送，调度锁串行化邮箱查询与提交。 */
    const int32_t previous_lock = osKernelLock();
    if (previous_lock < 0){return HAL_ERROR;}
    collect_tx(handle);
    HAL_StatusTypeDef status;
    if (tx != NULL && (tx->state == USER_CAN_TX_SUBMITTED || tx->state == USER_CAN_TX_ABORTING))
    {
        status = HAL_BUSY;
    }
    else if (HAL_CAN_GetTxMailboxesFreeLevel(handle) == 0U)
    {
        if (tx != NULL)
        {
            tx->state = USER_CAN_TX_WAITING;
        }
        status = HAL_BUSY;
    }
    else
    {
        memcpy(payload, data, length);
        status = HAL_CAN_AddTxMessage(handle, &header, payload, &mailbox);
        if (status == HAL_OK)
        {
            const uint32_t index = mailbox == CAN_TX_MAILBOX0 ? 0U : mailbox == CAN_TX_MAILBOX1 ? 1U : 2U;
            user_can_tx_t **owner = &can_tx[handle->Instance == CAN1 ? 0U : 1U][index];
            if (*owner != NULL)
            {
                /* 硬件可能在收割后完成并被 HAL 复用；失去归属证据时只报失败，不冒充完成。 */
                (*owner)->state = USER_CAN_TX_FAILED;
            }
            *owner = tx;
            if (tx != NULL)
            {
                tx->state = USER_CAN_TX_SUBMITTED;
                tx->mailbox = mailbox;
            }
        }
        else if (tx != NULL)
        {
            tx->state = USER_CAN_TX_FAILED;
        }
    }
    if (previous_lock == 0)
    {
        (void)osKernelRestoreLock(previous_lock);
    }
    return status;
}

void user_can_poll(CAN_HandleTypeDef *handle, user_can_tx_t *tx)
{
    const int32_t previous_lock = osKernelLock();
    if (previous_lock < 0)
    {
        return;
    }
    if (tx->state == USER_CAN_TX_SUBMITTED || tx->state == USER_CAN_TX_ABORTING)
    {
        collect_tx(handle);
    }
    if (previous_lock == 0)
    {
        (void)osKernelRestoreLock(previous_lock);
    }
}

HAL_StatusTypeDef user_can_abort(CAN_HandleTypeDef *handle, user_can_tx_t *tx)
{
    const int32_t previous_lock = osKernelLock();
    if (previous_lock < 0)
    {
        return HAL_ERROR;
    }
    collect_tx(handle);
    HAL_StatusTypeDef status = HAL_OK;
    if (tx->state == USER_CAN_TX_SUBMITTED)
    {
        status = HAL_CAN_AbortTxRequest(handle, tx->mailbox);
        if (status == HAL_OK)
        {
            tx->state = USER_CAN_TX_ABORTING;
        }
    }
    if (previous_lock == 0)
    {
        (void)osKernelRestoreLock(previous_lock);
    }
    return status;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *handle)
{
    if (handle->Instance == CAN1)
    {
        process_received_frames(handle, CAN_RX_FIFO0);
    }
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *handle)
{
    if (handle->Instance == CAN2)
    {
        process_received_frames(handle, CAN_RX_FIFO1);
    }
}
