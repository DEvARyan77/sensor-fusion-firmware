/**
 * @file  mpu6050.c
 * @brief MPU6050 IMU driver over I2C — register-level, no HAL sensor lib.
 *        Reads 6-axis accel + gyro, applies sensitivity scaling.
 */

#include "mpu6050.h"
#include "i2c_driver.h"
#include <string.h>

/* ── Register map (subset) ────────────────────────────────────────────── */
#define MPU_ADDR            0x68   /* AD0 pin low */
#define REG_PWR_MGMT_1      0x6B
#define REG_SMPLRT_DIV      0x19
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_XOUT_H    0x3B
#define REG_WHO_AM_I        0x75
#define WHO_AM_I_VAL        0x68

/* ── Sensitivity (LSB per unit) ───────────────────────────────────────── */
#define ACCEL_SENS_2G       16384.0f   /* ±2g range */
#define GYRO_SENS_250       131.0f     /* ±250°/s range */

sensor_status_t MPU6050_Init(void)
{
    uint8_t who;

    /* Verify device identity */
    if (I2C_Driver_ReadReg(MPU_ADDR, REG_WHO_AM_I, &who, 1) != I2C_OK) {
        return SENSOR_ERR_BUS;
    }
    if (who != WHO_AM_I_VAL) {
        return SENSOR_ERR_ID;
    }

    /* Wake up — clear sleep bit */
    uint8_t val = 0x00;
    I2C_Driver_WriteReg(MPU_ADDR, REG_PWR_MGMT_1, &val, 1);

    /* Sample rate divider: 1 kHz / (1 + SMPLRT_DIV) = 200 Hz → div = 4 */
    val = 4;
    I2C_Driver_WriteReg(MPU_ADDR, REG_SMPLRT_DIV, &val, 1);

    /* DLPF config: bandwidth 44 Hz accel / 42 Hz gyro */
    val = 0x03;
    I2C_Driver_WriteReg(MPU_ADDR, REG_CONFIG, &val, 1);

    /* Gyro: ±250°/s */
    val = 0x00;
    I2C_Driver_WriteReg(MPU_ADDR, REG_GYRO_CONFIG, &val, 1);

    /* Accel: ±2g */
    val = 0x00;
    I2C_Driver_WriteReg(MPU_ADDR, REG_ACCEL_CONFIG, &val, 1);

    return SENSOR_OK;
}

sensor_status_t MPU6050_Read(imu_data_t *out)
{
    uint8_t raw[14];

    /* Burst read 14 bytes starting at ACCEL_XOUT_H:
     * [0-1]=AX, [2-3]=AY, [4-5]=AZ, [6-7]=TEMP, [8-9]=GX, [10-11]=GY, [12-13]=GZ */
    if (I2C_Driver_ReadReg(MPU_ADDR, REG_ACCEL_XOUT_H, raw, 14) != I2C_OK) {
        return SENSOR_ERR_BUS;
    }

    /* Reconstruct signed 16-bit values */
    int16_t ax_raw = (int16_t)((raw[0]  << 8) | raw[1]);
    int16_t ay_raw = (int16_t)((raw[2]  << 8) | raw[3]);
    int16_t az_raw = (int16_t)((raw[4]  << 8) | raw[5]);
    int16_t gx_raw = (int16_t)((raw[8]  << 8) | raw[9]);
    int16_t gy_raw = (int16_t)((raw[10] << 8) | raw[11]);
    int16_t gz_raw = (int16_t)((raw[12] << 8) | raw[13]);

    /* Scale to physical units */
    out->accel_x = ax_raw / ACCEL_SENS_2G;   /* g */
    out->accel_y = ay_raw / ACCEL_SENS_2G;
    out->accel_z = az_raw / ACCEL_SENS_2G;
    out->gyro_x  = gx_raw / GYRO_SENS_250;   /* °/s */
    out->gyro_y  = gy_raw / GYRO_SENS_250;
    out->gyro_z  = gz_raw / GYRO_SENS_250;

    out->timestamp_ms = HAL_GetTick();
    return SENSOR_OK;
}
