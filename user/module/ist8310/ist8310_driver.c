#include "ist8310_driver.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

#include "ist8310_middleware.h"
#include "ist8310_reg.h"

typedef struct
{
    bool live;
    bool async_active;
    uint32_t async_start_tick;
    uint8_t async_payload[6];
    uint8_t last_verify_reg;
    uint8_t last_verify_wrote;
    uint8_t last_verify_read;
} ist8310_state_t;

typedef struct
{
    uint8_t reg;
    uint8_t val;
    uint8_t mask;
} ist8310_reg_cfg_t;

static ist8310_state_t drv;

/* 200 Hz 连续模式 + 2x 硬件平均 + 低有效 DRDY（匹配 RoboMaster C 板 PG3 FALLING EXTI3 与 VQF_MAG_DT = 0.005 s）。
 * 写入顺序须保持在 Standby 状态下完成 CNTL2/AVGCNTL/PDCNTL，最后写入 CNTL1 启动连续采样。 */
static const ist8310_reg_cfg_t cfg_table[] = {
    {IST8310_REG_CNTL2,   IST8310_CNTL2_DRDY_LOW_EN, IST8310_CNTL2_MASK},
    {IST8310_REG_AVGCNTL, IST8310_AVG_2X,            IST8310_AVG_MASK},
    {IST8310_REG_PDCNTL,  IST8310_PDCNTL_NORMAL,     IST8310_PDCNTL_MASK},
    {IST8310_REG_CNTL1,   IST8310_CNTL1_CONT_200HZ,  IST8310_CNTL1_MODE_MASK},
};

static void decode_mag_payload(const uint8_t payload[6], ist8310_sample_t *out)
{
    bool sat = false;

    for (uint32_t i = 0U; i < 3U; ++i)
    {
        const uint16_t u = (uint16_t)payload[2U * i] | ((uint16_t)payload[2U * i + 1U] << 8U);
        const int16_t raw = (int16_t)u;
        if (raw == INT16_MIN || raw == INT16_MAX)
        {
            sat = true;
        }
        out->data[i] = (float)raw * IST8310_MAG_SEN_UT_PER_LSB;
    }
    out->saturated = sat;
}

static ist8310_err_t write_and_verify(const ist8310_reg_cfg_t *cfg)
{
    uint8_t readback = 0U;

    if (!ist8310_bus_write_reg(cfg->reg, cfg->val))
    {
        return IST8310_ERR_BUS;
    }
    ist8310_delay_us(IST8310_WRITE_SYNC_US);

    if (cfg->mask == 0U)
    {
        return IST8310_OK;
    }
    if (!ist8310_bus_read_regs(cfg->reg, &readback, 1U))
    {
        return IST8310_ERR_BUS;
    }
    if ((readback & cfg->mask) != (cfg->val & cfg->mask))
    {
        drv.last_verify_reg = cfg->reg;
        drv.last_verify_wrote = (uint8_t)(cfg->val & cfg->mask);
        drv.last_verify_read = (uint8_t)(readback & cfg->mask);
        return IST8310_ERR_VERIFY;
    }
    return IST8310_OK;
}

ist8310_err_t ist8310_init(void)
{
    uint8_t chip_id = 0U;

    if (drv.async_active)
    {
        ist8310_bus_abort_it();
    }
    memset(&drv, 0, sizeof(drv));

    /* 硬件复位保证冷/热启动寄存器幂等。 */
    ist8310_rst_set(false);
    ist8310_delay_us(IST8310_RESET_LOW_US);
    ist8310_rst_set(true);
    ist8310_delay_us(IST8310_RESET_HIGH_US);

    if (!ist8310_bus_read_regs(IST8310_REG_WAI, &chip_id, 1U))
    {
        return IST8310_ERR_BUS;
    }
    if (chip_id != IST8310_WHO_AM_I_VALUE)
    {
        return IST8310_ERR_CHIP_ID;
    }

    /* 显式进入 Standby 模式再配置参数寄存器。 */
    if (!ist8310_bus_write_reg(IST8310_REG_CNTL1, IST8310_CNTL1_STANDBY))
    {
        return IST8310_ERR_BUS;
    }
    ist8310_delay_us(IST8310_WRITE_SYNC_US);

    for (size_t i = 0U; i < sizeof(cfg_table) / sizeof(cfg_table[0]); ++i)
    {
        const ist8310_err_t err = write_and_verify(&cfg_table[i]);
        if (err != IST8310_OK)
        {
            return err;
        }
    }

    drv.live = true;
    return IST8310_OK;
}

bool ist8310_is_live(void)
{
    return drv.live;
}

ist8310_err_t ist8310_drdy(bool *ready)
{
    uint8_t status = 0U;

    if (ready == NULL)
    {
        return IST8310_ERR_INVALID_ARG;
    }
    if (!drv.live)
    {
        return IST8310_ERR_NOT_READY;
    }
    if (!ist8310_bus_read_regs(IST8310_REG_STAT1, &status, 1U))
    {
        return IST8310_ERR_BUS;
    }

    *ready = (status & IST8310_STAT1_DRDY_MASK) != 0U;
    return IST8310_OK;
}

ist8310_err_t ist8310_read_mag(ist8310_sample_t *out)
{
    uint8_t payload[6];

    if (out == NULL)
    {
        return IST8310_ERR_INVALID_ARG;
    }
    if (!drv.live)
    {
        return IST8310_ERR_NOT_READY;
    }
    if (!ist8310_bus_read_regs(IST8310_REG_DATAXL, payload, 6U))
    {
        return IST8310_ERR_BUS;
    }

    decode_mag_payload(payload, out);
    return IST8310_OK;
}

bool ist8310_is_busy(void)
{
    return drv.async_active;
}

ist8310_err_t ist8310_start_read_mag(uint32_t now_tick)
{
    if (!drv.live)
    {
        return IST8310_ERR_NOT_READY;
    }
    if (drv.async_active)
    {
        return IST8310_ERR_BUSY;
    }
    if (!ist8310_bus_read_regs_it(IST8310_REG_DATAXL, drv.async_payload, 6U))
    {
        return IST8310_ERR_BUS;
    }
    drv.async_start_tick = now_tick;
    drv.async_active = true;
    return IST8310_OK;
}

ist8310_async_status_t ist8310_poll_mag(ist8310_sample_t *out, uint32_t now_tick, uint32_t timeout_ms)
{
    if (!drv.async_active)
    {
        return IST8310_ASYNC_IDLE;
    }

    const ist8310_bus_state_t bus_state = ist8310_bus_take_it_state();
    if (bus_state == IST8310_BUS_DONE)
    {
        drv.async_active = false;
        if (out != NULL)
        {
            decode_mag_payload(drv.async_payload, out);
        }
        return IST8310_ASYNC_DONE;
    }
    if (bus_state == IST8310_BUS_ERROR || bus_state == IST8310_BUS_IDLE)
    {
        drv.async_active = false;
        return IST8310_ASYNC_ERROR;
    }

    if (timeout_ms > 0U && (now_tick - drv.async_start_tick) >= timeout_ms)
    {
        ist8310_bus_abort_it();
        drv.async_active = false;
        return IST8310_ASYNC_TIMEOUT;
    }
    return IST8310_ASYNC_BUSY;
}
