#ifndef IST8310_MIDDLEWARE_H
#define IST8310_MIDDLEWARE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    IST8310_BUS_IDLE = 0,
    IST8310_BUS_BUSY,
    IST8310_BUS_DONE,
    IST8310_BUS_ERROR
} ist8310_bus_state_t;

/* 控制硬件复位引脚 RSTN_IST8310 (PG6)：false 拉低复位，true 拉高释放。 */
void ist8310_rst_set(bool high);

/* 启动期阻塞 I2C3 寄存器读写接口：成功返回 true，NACK/总线错误或超时返回 false。 */
bool ist8310_bus_read_regs(uint8_t reg, uint8_t *buf, uint16_t len);
bool ist8310_bus_write_reg(uint8_t reg, uint8_t val);

/* 运行期非阻塞中断读接口（需 CubeMX 开启 I2C3_EV_IRQn 与 I2C3_ER_IRQn，抢占优先级 5）：
 * 调用方须保证 buf 位于静态内存且在完成/错误/中止前不被覆写或释放。 */
bool ist8310_bus_read_regs_it(uint8_t reg, uint8_t *buf, uint16_t len);
/* 原子读取异步传输状态；DONE/ERROR 消费后自动回到 IDLE。 */
ist8310_bus_state_t ist8310_bus_take_it_state(void);
/* 非阻塞中止超时/异常的异步传输并复位 I2C3 外设状态机。 */
void ist8310_bus_abort_it(void);

/* 微秒级阻塞延时，由 DWT 周期计数器实现，调度器启动前后均可安全调用。 */
void ist8310_delay_us(uint32_t us);

#endif /* IST8310_MIDDLEWARE_H */
