/* fusion.h */
#ifndef FUSION_H
#define FUSION_H
#include "mpu6050.h"
#include "bmp280.h"

typedef struct {
    float pitch_deg, roll_deg;
    float temp_c, pressure_pa;
    uint32_t timestamp_ms;
} fusion_output_t;

void Fusion_Update(const imu_data_t *imu, const baro_data_t *baro, fusion_output_t *out);
#endif
