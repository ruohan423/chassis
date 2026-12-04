#ifndef SENTRY_CHASSIS_CANCOM_TASK_H
#define SENTRY_CHASSIS_CANCOM_TASK_H

#define CANCOM_TASK_REMOTE_FRAME_FLAG  0x01U
#define CANCOM_TASK_RADAR_FRAME_FLAG   0x02U

void CanCom_Task(void *argument);
void CanCom_TaskNotifyRemoteFrame(void);
void CanCom_TaskNotifyRadarFrame(void);

#endif //SENTRY_CHASSIS_CANCOM_TASK_H
