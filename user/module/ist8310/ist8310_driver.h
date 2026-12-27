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
    IST8310_ERR_INVALID_ARG
} ist8310_err_t;

/* 单次三轴磁力计样本：单位 uT（传感器原生坐标系）；saturated 标记原始 LSB 触及 int16 满量程。 */
typedef struct
{
    float data[3];
    bool saturated;
} ist8310_sample_t;

/* 硬件复位、校验 WHO_AM_I (0x10)、配置 200 Hz 连续输出 + 低有效 DRDY 并回读校验。 */
ist8310_err_t ist8310_init(void);
bool ist8310_is_live(void);

/* 运行期采样接口：失败时不覆写调用方输出缓冲。 */
ist8310_err_t ist8310_drdy(bool *ready);
ist8310_err_t ist8310_read_mag(ist8310_sample_t *out);

#endif /* IST8310_DRIVER_H */
