#ifndef IST8310_DRIVER_H
#define IST8310_DRIVER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    IST8310_OK = 0,
    IST8310_ERR_BUS,
    IST8310_ERR_CHIP_ID,
    IST8310_ERR_VERIFY,
    IST8310_ERR_NOT_READY,
    IST8310_ERR_INVALID_ARG,
    IST8310_ERR_BUSY
} ist8310_err_t;

typedef enum
{
    IST8310_ASYNC_IDLE = 0,
    IST8310_ASYNC_BUSY,
    IST8310_ASYNC_DONE,
    IST8310_ASYNC_ERROR,
    IST8310_ASYNC_TIMEOUT
} ist8310_async_status_t;

/* 单次三轴磁力计样本：单位 uT（传感器原生坐标系）；saturated 标记原始 LSB 触及 int16 满量程。 */
typedef struct
{
    float data[3];
    bool saturated;
} ist8310_sample_t;

/* 硬件复位、校验 WHO_AM_I (0x10)、配置 200 Hz 连续输出 + 低有效 DRDY 并回读校验。 */
ist8310_err_t ist8310_init(void);
bool ist8310_is_live(void);

/* 阻塞采样接口（供启动或离线测试使用）：失败时不覆写调用方输出缓冲。 */
ist8310_err_t ist8310_drdy(bool *ready);
ist8310_err_t ist8310_read_mag(ist8310_sample_t *out);

/* 运行期非阻塞中断采样接口（零阻塞 1 kHz 陀螺主环）：
 * start_read_mag 发起 6 字节突发中断读；poll_mag 检查完成/错误/超时并解码输出，失败时不覆写 out。 */
bool ist8310_is_busy(void);
ist8310_err_t ist8310_start_read_mag(uint32_t now_tick);
ist8310_async_status_t ist8310_poll_mag(ist8310_sample_t *out, uint32_t now_tick, uint32_t timeout_ms);

#endif /* IST8310_DRIVER_H */
