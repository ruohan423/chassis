#ifndef SENTRY_CHASSIS_USER_CAN_H
#define SENTRY_CHASSIS_USER_CAN_H

#include <stdbool.h>
#include <stdint.h>

#include "can.h"

#define USER_CAN_DATA_LENGTH 8U

typedef struct
{
    uint32_t id;
    uint8_t data[USER_CAN_DATA_LENGTH];
    uint8_t length;
    bool extended;
} user_can_frame_t;

/* frame 仅在本次回调内有效。 */
typedef void (*can_rx_cb_t)(CAN_HandleTypeDef *handle, const user_can_frame_t *frame);

/* 启动总线或从 bus-off 恢复，已在线直接返回 true。 */
bool user_can_start(CAN_HandleTypeDef *handle);
bool user_can_stop(CAN_HandleTypeDef *handle);
void user_can_callback(CAN_HandleTypeDef *handle, can_rx_cb_t cb);
typedef enum
{
    USER_CAN_TX_IDLE,
    USER_CAN_TX_WAITING,
    USER_CAN_TX_SUBMITTED,
    USER_CAN_TX_ABORTING,
    USER_CAN_TX_COMPLETE,
    USER_CAN_TX_FAILED,
} user_can_tx_state_t;

typedef struct
{
    user_can_tx_state_t state;
    uint32_t mailbox;
} user_can_tx_t;

/* 总线离线返回 HAL_ERROR，邮箱满返回 HAL_BUSY；HAL_OK 仅表示数据已同步复制到邮箱。 */
HAL_StatusTypeDef user_can_send(CAN_HandleTypeDef *handle, uint32_t standard_id,
                                const uint8_t *data, uint8_t length);
/* 仅任务侧调用；tx 可为 NULL（不跟踪），否则在完成或失败前保持有效，轮询和中止使用同一 CAN 句柄。 */
HAL_StatusTypeDef user_can_submit(CAN_HandleTypeDef *handle, uint32_t standard_id,
                                  const uint8_t *data, uint8_t length, user_can_tx_t *tx);
void user_can_poll(CAN_HandleTypeDef *handle, user_can_tx_t *tx);
/* HAL_OK 仅表示提出中止请求，须继续轮询直到邮箱实际释放。 */
HAL_StatusTypeDef user_can_abort(CAN_HandleTypeDef *handle, user_can_tx_t *tx);

#endif
