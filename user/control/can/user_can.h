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
/* 总线离线返回 HAL_ERROR，邮箱满返回 HAL_BUSY。 */
HAL_StatusTypeDef user_can_send(CAN_HandleTypeDef *handle, uint32_t standard_id,
                                const uint8_t *data, uint8_t length);

#endif
