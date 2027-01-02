#ifndef SENTRY_CHASSIS_POWER_ID_TASK_H
#define SENTRY_CHASSIS_POWER_ID_TASK_H

#include <stdbool.h>
#include <stdint.h>

#include "chassis.h"

/* 仅 CHASSIS_POWER_ID_ENABLE != 0U 时动态创建独立功率标定线程（不占 CubeMX 正式线程槽）。 */
bool PowerId_TaskStart(float period_s);
void PowerId_Task(void *argument);
/* 仅 CHASSIS_POWER_ID_ENABLE != 0U 时由 Chassis_Task 在每拍调用：
 * 自动空转扫速期间注入安全限幅的 stick_wz，任何急停/离档/失联/人工拨杆/超时当拍立即熔断让权。 */
void PowerId_ApplyCommand(uint32_t tick, chassis_command_t *command);

#endif
