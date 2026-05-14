/* bmp280.h */
#ifndef BMP280_H
#define BMP280_H
#include <stdint.h>
#include "mpu6050.h"   /* sensor_status_t */

typedef struct {
    float temp_c;
    float pressure_pa;
} baro_data_t;

typedef struct {
    uint16_t T1; int16_t T2, T3;
    uint16_t P1; int16_t P2, P3, P4, P5, P6, P7, P8, P9;
} bmp280_calib_t;

sensor_status_t BMP280_Init(void);
sensor_status_t BMP280_Read(baro_data_t *out);
#endif
