#include <rtthread.h>
#include <rtdevice.h>

#include "mpu6050.h"

static struct rt_i2c_bus_device *mpu_bus;
static rt_bool_t mpu_initialized;
static struct rt_mutex mpu_lock;
static rt_bool_t mpu_lock_initialized;

static rt_err_t mpu_lock_prepare(void)
{
    rt_err_t ret;

    if (mpu_lock_initialized)
        return RT_EOK;

    ret = rt_mutex_init(&mpu_lock, "mpu", RT_IPC_FLAG_FIFO);
    if (ret == RT_EOK)
        mpu_lock_initialized = RT_TRUE;
    return ret;
}

static rt_err_t mpu_read_reg(struct rt_i2c_bus_device *bus,
                                    rt_uint8_t reg,
                                    rt_uint8_t *value)
{
    struct rt_i2c_msg msgs[2];
    rt_size_t transferred;

    if ((bus == RT_NULL) || (value == RT_NULL))
        return -RT_EINVAL;

    msgs[0].addr = MPU6050_ADDR;
    msgs[0].flags = RT_I2C_WR;
    msgs[0].len = 1;
    msgs[0].buf = &reg;
    msgs[1].addr = MPU6050_ADDR;
    msgs[1].flags = RT_I2C_RD;
    msgs[1].len = 1;
    msgs[1].buf = value;

    transferred = rt_i2c_transfer(bus, msgs, 2);
    return (transferred == 2) ? RT_EOK : MPU6050_ERR_TRANSFER;
}

static rt_err_t mpu_write_reg(struct rt_i2c_bus_device *bus,
                                     rt_uint8_t reg,
                                     rt_uint8_t value)
{
    rt_uint8_t buffer[2];
    struct rt_i2c_msg msg;
    rt_size_t transferred;

    if (bus == RT_NULL)
        return -RT_EINVAL;

    buffer[0] = reg;
    buffer[1] = value;
    msg.addr = MPU6050_ADDR;
    msg.flags = RT_I2C_WR;
    msg.len = 2;
    msg.buf = buffer;

    transferred = rt_i2c_transfer(bus, &msg, 1);
    return (transferred == 1) ? RT_EOK : MPU6050_ERR_TRANSFER;
}

static rt_int16_t mpu_decode_i16(const rt_uint8_t *bytes)
{
    return (rt_int16_t)(((rt_uint16_t)bytes[0] << 8) | bytes[1]);
}

static rt_err_t mpu_apply_config(struct rt_i2c_bus_device *bus)
{
    rt_err_t ret;

    ret = mpu_write_reg(bus, MPU6050_REG_PWR_MGMT_1, 0x80);
    if (ret != RT_EOK) return ret;
    rt_thread_mdelay(100);
    ret = mpu_write_reg(bus, MPU6050_REG_PWR_MGMT_1, 0x01);
    if (ret != RT_EOK) return ret;
    rt_thread_mdelay(100);
    ret = mpu_write_reg(bus, MPU6050_REG_INT_ENABLE, 0x00);
    if (ret != RT_EOK) return ret;
    ret = mpu_write_reg(bus, MPU6050_REG_CONFIG, 0x03);
    if (ret != RT_EOK) return ret;
    ret = mpu_write_reg(bus, MPU6050_REG_SMPLRT_DIV, 0x04);
    if (ret != RT_EOK) return ret;
    ret = mpu_write_reg(bus, MPU6050_REG_GYRO_CONFIG, 0x18);
    if (ret != RT_EOK) return ret;
    return mpu_write_reg(bus, MPU6050_REG_ACCEL_CONFIG, 0x00);
}

rt_err_t mpu6050_init(void)
{
    struct rt_i2c_bus_device *bus;
    rt_uint8_t who_am_i;
    rt_err_t ret;

    ret = mpu_lock_prepare();
    if (ret != RT_EOK)
        return ret;

    ret = rt_mutex_take(&mpu_lock, RT_WAITING_FOREVER);
    if (ret != RT_EOK)
        return ret;

    bus = (struct rt_i2c_bus_device *)rt_device_find("i2c1");
    if (bus == RT_NULL)
    {
        ret = MPU6050_ERR_BUS;
        goto exit;
    }

    ret = mpu_read_reg(bus, MPU6050_REG_WHO_AM_I, &who_am_i);
    if (ret != RT_EOK)
        goto exit;
    if (who_am_i != MPU6050_WHO_AM_I_VALUE)
    {
        ret = MPU6050_ERR_ID;
        goto exit;
    }

    ret = mpu_apply_config(bus);
    if (ret != RT_EOK)
        goto exit;

    mpu_bus = bus;
    mpu_initialized = RT_TRUE;

exit:
    rt_mutex_release(&mpu_lock);
    return ret;
}

rt_err_t mpu6050_read_raw(mpu6050_raw_data_t *out,
                           rt_tick_t *elapsed_ticks)
{
    rt_uint8_t reg = MPU6050_REG_INT_STATUS;
    rt_uint8_t sample[15];
    struct rt_i2c_msg msgs[2];
    rt_tick_t start;
    rt_tick_t end;
    rt_size_t transferred;
    rt_err_t ret;

    if ((out == RT_NULL) || (elapsed_ticks == RT_NULL))
        return -RT_EINVAL;
    *elapsed_ticks = 0;

    if (!mpu_lock_initialized)
        return MPU6050_ERR_NOT_READY;
    if (rt_mutex_take(&mpu_lock, rt_tick_from_millisecond(2)) != RT_EOK)
        return MPU6050_ERR_NOT_READY;

    if ((!mpu_initialized) || (mpu_bus == RT_NULL))
    {
        ret = MPU6050_ERR_NOT_READY;
        goto exit;
    }

    msgs[0].addr = MPU6050_ADDR;
    msgs[0].flags = RT_I2C_WR;
    msgs[0].len = 1;
    msgs[0].buf = &reg;
    msgs[1].addr = MPU6050_ADDR;
    msgs[1].flags = RT_I2C_RD;
    msgs[1].len = sizeof(sample);
    msgs[1].buf = sample;

    start = rt_tick_get();
    transferred = rt_i2c_transfer(mpu_bus, msgs, 2);
    end = rt_tick_get();
    *elapsed_ticks = end - start;
    if (transferred != 2 || (sample[0] & 0x01) == 0)
    {
        ret = MPU6050_ERR_TRANSFER;
        goto exit;
    }

    rt_memcpy(out->bytes, &sample[1], sizeof(out->bytes));
    out->accel_x = mpu_decode_i16(&out->bytes[0]);
    out->accel_y = mpu_decode_i16(&out->bytes[2]);
    out->accel_z = mpu_decode_i16(&out->bytes[4]);
    out->temperature = mpu_decode_i16(&out->bytes[6]);
    out->gyro_x = mpu_decode_i16(&out->bytes[8]);
    out->gyro_y = mpu_decode_i16(&out->bytes[10]);
    out->gyro_z = mpu_decode_i16(&out->bytes[12]);
    ret = RT_EOK;

exit:
    rt_mutex_release(&mpu_lock);
    return ret;
}

rt_err_t mpu6050_read_config(mpu6050_config_t *out)
{
    mpu6050_config_t config;
    rt_err_t ret;

    if (out == RT_NULL) return -RT_EINVAL;
    if (!mpu_lock_initialized)
        return MPU6050_ERR_NOT_READY;
    if (rt_mutex_take(&mpu_lock, RT_WAITING_FOREVER) != RT_EOK)
        return MPU6050_ERR_NOT_READY;
    if ((!mpu_initialized) || (mpu_bus == RT_NULL))
    {
        ret = MPU6050_ERR_NOT_READY;
        goto exit;
    }

    ret = mpu_read_reg(mpu_bus, MPU6050_REG_WHO_AM_I, &config.who_am_i);
    if (ret != RT_EOK) goto exit;
    ret = mpu_read_reg(mpu_bus, MPU6050_REG_PWR_MGMT_1, &config.pwr_mgmt_1);
    if (ret != RT_EOK) goto exit;
    ret = mpu_read_reg(mpu_bus, MPU6050_REG_CONFIG, &config.config);
    if (ret != RT_EOK) goto exit;
    ret = mpu_read_reg(mpu_bus, MPU6050_REG_GYRO_CONFIG, &config.gyro_config);
    if (ret != RT_EOK) goto exit;
    ret = mpu_read_reg(mpu_bus, MPU6050_REG_ACCEL_CONFIG, &config.accel_config);
    if (ret != RT_EOK) goto exit;
    ret = mpu_read_reg(mpu_bus, MPU6050_REG_INT_STATUS, &config.int_status);
    if (ret != RT_EOK) goto exit;
    ret = mpu_read_reg(mpu_bus, MPU6050_REG_INT_PIN_CFG, &config.int_pin_cfg);
    if (ret != RT_EOK) goto exit;
    ret = mpu_read_reg(mpu_bus, MPU6050_REG_INT_ENABLE, &config.int_enable);
    if (ret != RT_EOK) goto exit;
    ret = mpu_read_reg(mpu_bus, MPU6050_REG_SMPLRT_DIV, &config.smplrt_div);
    if (ret != RT_EOK) goto exit;

    *out = config;
exit:
    rt_mutex_release(&mpu_lock);
    return ret;
}

rt_err_t mpu6050_set_data_ready_interrupt(rt_bool_t enable)
{
    rt_err_t ret;

    if (!mpu_lock_initialized)
        return MPU6050_ERR_NOT_READY;
    if (rt_mutex_take(&mpu_lock, RT_WAITING_FOREVER) != RT_EOK)
        return MPU6050_ERR_NOT_READY;
    if ((!mpu_initialized) || (mpu_bus == RT_NULL))
    {
        ret = MPU6050_ERR_NOT_READY;
        goto exit;
    }

    if (enable)
    {
        ret = mpu_write_reg(mpu_bus, MPU6050_REG_INT_PIN_CFG, 0x80);
        if (ret == RT_EOK)
            ret = mpu_write_reg(mpu_bus, MPU6050_REG_INT_ENABLE, 0x01);
        goto exit;
    }

    ret = mpu_write_reg(mpu_bus, MPU6050_REG_INT_ENABLE, 0x00);
    if (ret == RT_EOK)
        ret = mpu_write_reg(mpu_bus, MPU6050_REG_INT_PIN_CFG, 0x00);

exit:
    rt_mutex_release(&mpu_lock);
    return ret;
}
