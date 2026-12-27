#include "ist8310_middleware.h"

#include "i2c.h"
#include "ist8310_reg.h"
#include "main.h"
#include "user_dwt.h"

/* 3 ms 有界超时：400 kHz 下 6 字节突发读约 202 us，3 ms 可跨过 1 ms tick 边界并留足 >10x 余量，
 * 同时在总线异常时不长期阻塞 1 kHz INS_Task。 */
#define IST8310_I2C_TIMEOUT_MS 3U

void ist8310_rst_set(bool high)
{
    HAL_GPIO_WritePin(RSTN_IST8310_GPIO_Port, RSTN_IST8310_Pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool ist8310_bus_read_regs(uint8_t reg, uint8_t *buf, uint16_t len)
{
    if (buf == NULL || len == 0U)
    {
        return false;
    }
    return HAL_I2C_Mem_Read(&hi2c3, IST8310_I2C_ADDR_8BIT, reg, I2C_MEMADD_SIZE_8BIT,
                            buf, len, IST8310_I2C_TIMEOUT_MS) == HAL_OK;
}

bool ist8310_bus_write_reg(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(&hi2c3, IST8310_I2C_ADDR_8BIT, reg, I2C_MEMADD_SIZE_8BIT,
                             &val, 1U, IST8310_I2C_TIMEOUT_MS) == HAL_OK;
}

void ist8310_delay_us(uint32_t us)
{
    while (us > 1000000U)
    {
        (void)dwt_delay_us(1000000U);
        us -= 1000000U;
    }
    if (us > 0U)
    {
        (void)dwt_delay_us(us);
    }
}
