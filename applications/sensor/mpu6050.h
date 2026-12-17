#ifndef BALANCECAR_MPU6050_H
#define BALANCECAR_MPU6050_H

#include <rtthread.h>
#include <rtdevice.h>

#define MPU6050_ADDR                0x68
#define MPU6050_REG_WHO_AM_I       0x75
#define MPU6050_REG_PWR_MGMT_1     0x6B
#define MPU6050_REG_CONFIG          0x1A
#define MPU6050_REG_GYRO_CONFIG     0x1B
#define MPU6050_REG_ACCEL_CONFIG    0x1C
#define MPU6050_REG_SMPLRT_DIV      0x19
#define MPU6050_REG_INT_STATUS      0x3A
#define MPU6050_REG_INT_PIN_CFG     0x37
#define MPU6050_REG_INT_ENABLE      0x38
#define MPU6050_REG_ACCEL_XOUT_H    0x3B

#define MPU6050_WHO_AM_I_VALUE      0x68

#define MPU6050_ERR_BUS             (-RT_ENOSYS)
#define MPU6050_ERR_ID              (-RT_ERROR)
#define MPU6050_ERR_TRANSFER        (-RT_EIO)
#define MPU6050_ERR_NOT_READY       (-RT_EBUSY)

typedef struct
{
    rt_uint8_t bytes[14];
    rt_int16_t accel_x;
    rt_int16_t accel_y;
    rt_int16_t accel_z;
    rt_int16_t temperature;
    rt_int16_t gyro_x;
    rt_int16_t gyro_y;
    rt_int16_t gyro_z;
} mpu6050_raw_data_t;

typedef struct
{
    rt_uint8_t who_am_i;
    rt_uint8_t pwr_mgmt_1;
    rt_uint8_t config;
    rt_uint8_t gyro_config;
    rt_uint8_t accel_config;
    rt_uint8_t int_status;
    rt_uint8_t int_pin_cfg;
    rt_uint8_t int_enable;
    rt_uint8_t smplrt_div;
} mpu6050_config_t;

rt_err_t mpu6050_init(void);
rt_err_t mpu6050_read_raw(mpu6050_raw_data_t *out,
                           rt_tick_t *elapsed_ticks);
rt_err_t mpu6050_read_config(mpu6050_config_t *out);
rt_err_t mpu6050_set_data_ready_interrupt(rt_bool_t enable);

#endif
