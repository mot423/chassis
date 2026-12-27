#ifndef IST8310_MIDDLEWARE_H
#define IST8310_MIDDLEWARE_H

#include <stdbool.h>
#include <stdint.h>

/* 控制硬件复位引脚 RSTN_IST8310 (PG6)：false 拉低复位，true 拉高释放。 */
void ist8310_rst_set(bool high);

/* I2C3 寄存器读写接口：成功返回 true，NACK/总线错误或超时返回 false。 */
bool ist8310_bus_read_regs(uint8_t reg, uint8_t *buf, uint16_t len);
bool ist8310_bus_write_reg(uint8_t reg, uint8_t val);

/* 微秒级阻塞延时，由 DWT 周期计数器实现，调度器启动前后均可安全调用。 */
void ist8310_delay_us(uint32_t us);

#endif /* IST8310_MIDDLEWARE_H */
