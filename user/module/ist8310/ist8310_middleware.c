#include "ist8310_middleware.h"

#include "FreeRTOS.h"
#include "task.h"
#include "i2c.h"
#include "ist8310_reg.h"
#include "main.h"
#include "user_dwt.h"

/* 启动期阻塞读写超时（仅 ist8310_init 使用，运行期 200 Hz 采样走非阻塞中断）。 */
#define IST8310_I2C_TIMEOUT_MS 3U

static volatile ist8310_bus_state_t it_state = IST8310_BUS_IDLE;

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

bool ist8310_bus_read_regs_it(uint8_t reg, uint8_t *buf, uint16_t len)
{
    if (buf == NULL || len == 0U)
    {
        return false;
    }
    /* 未启用 I2C3 NVIC 中断时立即返回失败，避免启动后无人响应导致外设滞留在 BUSY_RX。 */
    if (NVIC_GetEnableIRQ(I2C3_EV_IRQn) == 0U || NVIC_GetEnableIRQ(I2C3_ER_IRQn) == 0U)
    {
        return false;
    }
    /* 前置检查外设就绪与 BUSY 标志，规避 HAL_I2C_Mem_Read_IT 内部最长 25 ms 的 BUSY 忙等循环。 */
    if (hi2c3.State != HAL_I2C_STATE_READY || __HAL_I2C_GET_FLAG(&hi2c3, I2C_FLAG_BUSY) != RESET)
    {
        return false;
    }

    bool claimed = false;
    taskENTER_CRITICAL();
    if (it_state == IST8310_BUS_IDLE)
    {
        it_state = IST8310_BUS_BUSY;
        claimed = true;
    }
    taskEXIT_CRITICAL();
    if (!claimed)
    {
        return false;
    }

    if (HAL_I2C_Mem_Read_IT(&hi2c3, IST8310_I2C_ADDR_8BIT, reg, I2C_MEMADD_SIZE_8BIT, buf, len) != HAL_OK)
    {
        taskENTER_CRITICAL();
        if (it_state == IST8310_BUS_BUSY)
        {
            it_state = IST8310_BUS_IDLE;
        }
        taskEXIT_CRITICAL();
        return false;
    }
    return true;
}

ist8310_bus_state_t ist8310_bus_take_it_state(void)
{
    ist8310_bus_state_t state;

    taskENTER_CRITICAL();
    state = it_state;
    if (state == IST8310_BUS_DONE || state == IST8310_BUS_ERROR)
    {
        it_state = IST8310_BUS_IDLE;
    }
    taskEXIT_CRITICAL();
    return state;
}

void ist8310_bus_abort_it(void)
{
    /* 先关断 I2C3 中断并清状态，防止迟到 ISR 与外设软复位竞态。 */
    taskENTER_CRITICAL();
    __HAL_I2C_DISABLE_IT(&hi2c3, I2C_IT_EVT | I2C_IT_BUF | I2C_IT_ERR);
    it_state = IST8310_BUS_IDLE;
    taskEXIT_CRITICAL();

    /* STM32F4 HAL_I2C_DeInit/Init 不含阻塞等待，且通过 SWRST 释放可能卡死的 BUSY 与 HAL Lock。 */
    (void)HAL_I2C_DeInit(&hi2c3);
    (void)HAL_I2C_Init(&hi2c3);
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

/* I2C3_EV_IRQn / I2C3_ER_IRQn 在 CubeMX 中须配置抢占优先级 5（等于 configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY），
 * 仅在此回调中更新单一枚举状态，不执行阻塞或复杂解码。 */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c != &hi2c3)
    {
        return;
    }
    const UBaseType_t saved = taskENTER_CRITICAL_FROM_ISR();
    if (it_state == IST8310_BUS_BUSY)
    {
        it_state = IST8310_BUS_DONE;
    }
    taskEXIT_CRITICAL_FROM_ISR(saved);
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c != &hi2c3)
    {
        return;
    }
    const UBaseType_t saved = taskENTER_CRITICAL_FROM_ISR();
    if (it_state == IST8310_BUS_BUSY)
    {
        it_state = IST8310_BUS_ERROR;
    }
    taskEXIT_CRITICAL_FROM_ISR(saved);
}

void HAL_I2C_AbortCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c != &hi2c3)
    {
        return;
    }
    const UBaseType_t saved = taskENTER_CRITICAL_FROM_ISR();
    if (it_state == IST8310_BUS_BUSY)
    {
        it_state = IST8310_BUS_ERROR;
    }
    taskEXIT_CRITICAL_FROM_ISR(saved);
}
