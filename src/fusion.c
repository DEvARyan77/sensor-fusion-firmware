/**
 * @file  fusion.c
 * @brief Complementary filter for pitch/roll estimation.
 *
 * Fuses accelerometer (low-freq accurate, high-freq noisy) with
 * gyroscope (high-freq accurate, low-freq drifts) using:
 *
 *   angle = ALPHA * (angle + gyro * dt) + (1 - ALPHA) * accel_angle
 *
 * ALPHA = 0.98 gives a time constant of ~50 * dt / (1 - ALPHA) = 2.5 s
 * which filters accelerometer noise while correcting gyro drift.
 */

#include "fusion.h"
#include <math.h>

#define ALPHA           0.98f
#define DT_S            (1.0f / 200.0f)    /* 200 Hz IMU rate */
#define RAD_TO_DEG      57.2957795f

static float pitch = 0.0f;
static float roll  = 0.0f;

void Fusion_Update(const imu_data_t *imu, const baro_data_t *baro, fusion_output_t *out)
{
    /* Accel-derived angles (noisy but absolute) */
    float accel_pitch = atan2f(imu->accel_x,
                                sqrtf(imu->accel_y * imu->accel_y +
                                      imu->accel_z * imu->accel_z)) * RAD_TO_DEG;
    float accel_roll  = atan2f(imu->accel_y,
                                sqrtf(imu->accel_x * imu->accel_x +
                                      imu->accel_z * imu->accel_z)) * RAD_TO_DEG;

    /* Integrate gyro (fast, drifts over time) */
    float gyro_pitch = pitch + imu->gyro_y * DT_S;
    float gyro_roll  = roll  + imu->gyro_x * DT_S;

    /* Complementary blend */
    pitch = ALPHA * gyro_pitch + (1.0f - ALPHA) * accel_pitch;
    roll  = ALPHA * gyro_roll  + (1.0f - ALPHA) * accel_roll;

    out->pitch_deg    = pitch;
    out->roll_deg     = roll;
    out->temp_c       = baro->temp_c;
    out->pressure_pa  = baro->pressure_pa;
    out->timestamp_ms = imu->timestamp_ms;
}
