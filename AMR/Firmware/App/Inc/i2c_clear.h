#ifndef I2C_CLEAR_H
#define I2C_CLEAR_H
#include <stdint.h>

enum { I2C_CLEAR_SCL = 1U, I2C_CLEAR_SDA = 2U };
typedef enum {
    I2C_CLEAR_IDLE = 0, I2C_CLEAR_RECOVERED = 1,
    I2C_CLEAR_SCL_LOW = 2, I2C_CLEAR_SDA_LOW = 3
} I2CClearStatus;
typedef struct {
    void *context;
    /* release=1 means open drain HIGH-Z, NEVER actively drive HIGH. */
    void (*set)(void *context, uint32_t line, uint32_t release);
    uint32_t (*read)(void *context); /* bit 0 SCL, bit 1 SDA */
    void (*delay_us)(void *context, uint32_t us);
} I2CClearIO;
typedef struct {
    uint32_t initial_lines, final_lines, pulses, status;
} I2CClearReport;
/* Sole controller, peripheral disabled, no task/ISR may own the bus. Boot only.
   NXP UM10204 rev 7.0 section 3.1.16: nine clocks for SDA stuck LOW. */
I2CClearReport I2C_ClearBoot(const I2CClearIO *io);
#endif
