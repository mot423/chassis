#ifndef IST8310_REG_H
#define IST8310_REG_H

#include <stdint.h>

/* 器件地址：RoboMaster 开发板 C 型 CAD0/CAD1 悬空，默认 7 位地址 0x0E（HAL 8 位左移地址 0x1C）。 */
#define IST8310_I2C_ADDR_7BIT        0x0EU
#define IST8310_I2C_ADDR_8BIT        ((uint16_t)(IST8310_I2C_ADDR_7BIT << 1U))

/* 寄存器地址表（iSentek IST8310） */
#define IST8310_REG_WAI              0x00U
#define IST8310_REG_STAT1            0x02U
#define IST8310_REG_DATAXL           0x03U
#define IST8310_REG_DATAXH           0x04U
#define IST8310_REG_DATAYL           0x05U
#define IST8310_REG_DATAYH           0x06U
#define IST8310_REG_DATAZL           0x07U
#define IST8310_REG_DATAZH           0x08U
#define IST8310_REG_STAT2            0x09U
#define IST8310_REG_CNTL1            0x0AU
#define IST8310_REG_CNTL2            0x0BU
#define IST8310_REG_STR              0x0CU
#define IST8310_REG_AVGCNTL          0x41U
#define IST8310_REG_PDCNTL           0x42U

/* 芯片识别与状态位 */
#define IST8310_WHO_AM_I_VALUE       0x10U
#define IST8310_STAT1_DRDY_MASK      0x01U
#define IST8310_STAT1_DOR_MASK       0x02U

/* CNTL1 (0x0A)：工作模式与连续输出速率 */
#define IST8310_CNTL1_STANDBY        0x00U
#define IST8310_CNTL1_SINGLE         0x01U
#define IST8310_CNTL1_CONT_10HZ      0x03U
#define IST8310_CNTL1_CONT_20HZ      0x05U
#define IST8310_CNTL1_CONT_50HZ      0x07U
#define IST8310_CNTL1_CONT_100HZ     0x06U
#define IST8310_CNTL1_CONT_200HZ     0x0BU
#define IST8310_CNTL1_MODE_MASK      0x0FU

/* CNTL2 (0x0B)：DRDY 中断使能与极性（DREN=1, DRP=0 -> 低电平有效下降沿，匹配 PG3 FALLING EXTI3） */
#define IST8310_CNTL2_SRST           0x01U
#define IST8310_CNTL2_DRP_HIGH       0x04U
#define IST8310_CNTL2_DREN           0x08U
#define IST8310_CNTL2_DRDY_LOW_EN    IST8310_CNTL2_DREN
#define IST8310_CNTL2_MASK           (IST8310_CNTL2_DREN | IST8310_CNTL2_DRP_HIGH)

/* AVGCNTL (0x41)：片内平均次数（200 Hz 连续模式须用 2x 平均 0x09 以满足 5 ms 采样周期） */
#define IST8310_AVG_2X               0x09U
#define IST8310_AVG_4X               0x12U
#define IST8310_AVG_8X               0x1BU
#define IST8310_AVG_16X              0x24U
#define IST8310_AVG_MASK             0x3FU

/* PDCNTL (0x42)：AMR 置位/复位脉冲脉宽控制（数据手册推荐值 0xC0） */
#define IST8310_PDCNTL_NORMAL        0xC0U
#define IST8310_PDCNTL_MASK          0xC0U

/* 标称灵敏度：0.3 uT/LSB */
#define IST8310_MAG_SEN_UT_PER_LSB   0.3f

/* 复位与写同步延时（微秒） */
#define IST8310_RESET_LOW_US         50000U
#define IST8310_RESET_HIGH_US        50000U
#define IST8310_WRITE_SYNC_US        150U

#endif /* IST8310_REG_H */
