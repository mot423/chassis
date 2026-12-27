#ifndef CALIB_TASK_H
#define CALIB_TASK_H

#include <stdbool.h>
#include <stdint.h>

#include "calib_config.h"
#include "calibration.h"

#if CAL_ON_STARTUP != 0U
typedef enum
{
    IMU_CALIB_STAGE_IDLE     = 0U,
    IMU_CALIB_STAGE_SELFTEST = 1U,
    IMU_CALIB_STAGE_WARMUP   = 2U,
    IMU_CALIB_STAGE_SAMPLE   = 3U,
    IMU_CALIB_STAGE_DONE     = 4U,
    IMU_CALIB_STAGE_FAIL     = 5U
} imu_calib_stage_t;

/* 置于主 SRAM 的只读遥测块（仅 Calib_Task 写入）：供 EmberProbe 与温漂/零偏工作台实时查看阶段、进度与结果宏。 */
typedef struct
{
    float temp_c;           /* 当前片上温度，°C */
    float target_temp_c;    /* 预热目标温度 TEMP_TARGET_C，°C */
    float bias_x;           /* 校准结果 / 采样实时均值 X，rad/s */
    float bias_y;           /* 校准结果 / 采样实时均值 Y，rad/s */
    float bias_z;           /* 校准结果 / 采样实时均值 Z，rad/s */
    float sigma;            /* 交接给 VQF 的零偏标准差下限，rad/s */
    float ref_temp_c;       /* 静止采样段平均参考温度，°C */
    float gyr_std_max;      /* 采样段三轴陀螺实时最大标准差，rad/s */
    float acc_std_max;      /* 采样段三轴加计实时最大标准差，m/s² */
    uint32_t sample_count;  /* 已采集静止陀螺样本数 */
    uint32_t sample_target; /* 目标静止陀螺样本数 CAL_SAMPLES */
    uint32_t stable_n;      /* 预热当前连续稳定计数（两阶段累计） */
    uint32_t stable_target; /* 预热目标稳定次数（2 * TEMP_STABLE_N） */
    uint32_t progress_pct;  /* 总进度 0..100 */
    uint32_t tick_ms;       /* 最新遥测刷新 tick，ms */
    uint8_t stage;          /* imu_calib_stage_t */
    uint8_t last_status;    /* cal_status_t（失败原因码，成功为 CAL_OK=0） */
    uint8_t selftest_ok;    /* 1=自检通过或未启用，0=未完成或失败 */
    uint8_t ready;          /* 1=校准通过并已交接 INS_Task */
    uint8_t failed;         /* 1=校准失败并已回退固定零偏 */
    uint8_t reserved[3];
} imu_calib_live_t;

extern imu_calib_live_t imu_calib_live;
#endif

void Calib_Task(void *argument);
/* INS 启动阶段只调用一次；失败返回 false，回退固定零偏。 */
bool Calib_TaskStart(void);
/* 状态查询仅在内核运行、未锁调度的 INS 启动上下文调用。 */
bool Calib_IsReady(void);
bool Calib_IsFailed(void);
/* 仅在 Calib_IsReady 为真后调用；bias 至少 CAL_AXES 项，sigma 指向有效 float。 */
void Calib_GetBias(float *bias, float *sigma);

#endif
