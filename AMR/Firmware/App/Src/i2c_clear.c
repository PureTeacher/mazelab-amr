#include "i2c_clear.h"

static uint32_t WaitClock(const I2CClearIO *io)
{
    uint32_t waited;
    for (waited = 0; waited < 1000U; waited += 10U) {
        if (io->read(io->context) & I2C_CLEAR_SCL) return 1U;
        io->delay_us(io->context, 10U);
    }
    return (io->read(io->context) & I2C_CLEAR_SCL) != 0U;
}

I2CClearReport I2C_ClearBoot(const I2CClearIO *io)
{
    I2CClearReport r = {0, 0, 0, I2C_CLEAR_SCL_LOW};
    io->set(io->context, I2C_CLEAR_SDA, 1U);
    io->set(io->context, I2C_CLEAR_SCL, 1U);
    io->delay_us(io->context, 10U);
    r.initial_lines = io->read(io->context);
    if (!WaitClock(io)) goto done;
    if ((io->read(io->context) & 3U) == 3U) {
        r.status = I2C_CLEAR_IDLE;
        goto done;
    }
    /* Keep SDA released throughout all nine clocks, including the NACK bit.
       Do not mistake a HIGH data bit for a completed transaction. */
    for (r.pulses = 0; r.pulses < 9U; ++r.pulses) {
        io->set(io->context, I2C_CLEAR_SCL, 0U);
        io->delay_us(io->context, 10U);
        io->set(io->context, I2C_CLEAR_SCL, 1U);
        if (!WaitClock(io)) goto done;
        io->delay_us(io->context, 10U);
    }
    /* Complete the last falling edge before constructing a STOP. */
    io->set(io->context, I2C_CLEAR_SCL, 0U);
    io->delay_us(io->context, 10U);
    io->set(io->context, I2C_CLEAR_SDA, 0U);
    io->delay_us(io->context, 10U);
    io->set(io->context, I2C_CLEAR_SCL, 1U);
    if (!WaitClock(io)) goto done;
    io->delay_us(io->context, 10U);
    io->set(io->context, I2C_CLEAR_SDA, 1U);
    io->delay_us(io->context, 10U);
    r.status = (io->read(io->context) & I2C_CLEAR_SDA) ?
        I2C_CLEAR_RECOVERED : I2C_CLEAR_SDA_LOW;
done:
    io->set(io->context, I2C_CLEAR_SCL, 1U);
    io->set(io->context, I2C_CLEAR_SDA, 1U);
    r.final_lines = io->read(io->context);
    return r;
}
