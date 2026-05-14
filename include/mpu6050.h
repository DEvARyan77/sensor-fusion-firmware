/* mpu6050.h */
#ifndef MPU6050_H
#define MPU6050_H
#include <stdint.h>
#include "stm32f1xx_hal.h"

typedef enum { SENSOR_OK = 0, SENSOR_ERR_BUS, SENSOR_ERR_ID } sensor_status_t;

typedef struct {
    float accel_x, accel_y, accel_z;  /* g */
    float gyro_x,  gyro_y,  gyro_z;   /* °/s */
    uint32_t timestamp_ms;
} imu_data_t;

sensor_status_t MPU6050_Init(void);
sensor_status_t MPU6050_Read(imu_data_t *out);
#endif
