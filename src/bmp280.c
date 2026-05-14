/**
 * @file  bmp280.c
 * @brief BMP280 pressure/temperature driver over SPI — register-level.
 *        Uses Bosch compensation formulas from the datasheet.
 */

#include "bmp280.h"
#include "spi_driver.h"

/* ── Register map ─────────────────────────────────────────────────────── */
#define REG_CHIP_ID         0xD0
#define REG_RESET           0xE0
#define REG_CTRL_MEAS       0xF4
#define REG_CONFIG          0xF5
#define REG_PRESS_MSB       0xF7
#define REG_CALIB_00        0x88
#define BMP280_CHIP_ID      0x60
#define BMP280_RESET_VAL    0xB6

/* Compensation trim values loaded from OTP at init */
static bmp280_calib_t calib;

/* ── SPI helpers (R/W bit in MSB per BMP280 SPI protocol) ────────────── */
static void bmp_write(uint8_t reg, uint8_t val)
{
    SPI_Driver_CS_Low();
    SPI_Driver_Transmit(reg & 0x7F);   /* bit7=0 → write */
    SPI_Driver_Transmit(val);
    SPI_Driver_CS_High();
}

static void bmp_read(uint8_t reg, uint8_t *buf, uint8_t len)
{
    SPI_Driver_CS_Low();
    SPI_Driver_Transmit(reg | 0x80);   /* bit7=1 → read */
    SPI_Driver_Receive(buf, len);
    SPI_Driver_CS_High();
}

sensor_status_t BMP280_Init(void)
{
    uint8_t id;
    bmp_read(REG_CHIP_ID, &id, 1);
    if (id != BMP280_CHIP_ID) {
        return SENSOR_ERR_ID;
    }

    /* Soft reset */
    bmp_write(REG_RESET, BMP280_RESET_VAL);
    HAL_Delay(2);

    /* Read 24 bytes of calibration data from OTP (0x88–0x9F) */
    uint8_t raw_calib[24];
    bmp_read(REG_CALIB_00, raw_calib, 24);

    /* Parse little-endian calibration coefficients */
    calib.T1 = (uint16_t)(raw_calib[1]  << 8 | raw_calib[0]);
    calib.T2 = (int16_t) (raw_calib[3]  << 8 | raw_calib[2]);
    calib.T3 = (int16_t) (raw_calib[5]  << 8 | raw_calib[4]);
    calib.P1 = (uint16_t)(raw_calib[7]  << 8 | raw_calib[6]);
    calib.P2 = (int16_t) (raw_calib[9]  << 8 | raw_calib[8]);
    calib.P3 = (int16_t) (raw_calib[11] << 8 | raw_calib[10]);
    calib.P4 = (int16_t) (raw_calib[13] << 8 | raw_calib[12]);
    calib.P5 = (int16_t) (raw_calib[15] << 8 | raw_calib[14]);
    calib.P6 = (int16_t) (raw_calib[17] << 8 | raw_calib[16]);
    calib.P7 = (int16_t) (raw_calib[19] << 8 | raw_calib[18]);
    calib.P8 = (int16_t) (raw_calib[21] << 8 | raw_calib[20]);
    calib.P9 = (int16_t) (raw_calib[23] << 8 | raw_calib[22]);

    /* Normal mode, oversampling x2 temp, x16 pressure, t_standby=500ms */
    bmp_write(REG_CONFIG,    0xA0);   /* t_sb=500ms, filter coeff=16 */
    bmp_write(REG_CTRL_MEAS, 0x57);   /* osrs_t=x2, osrs_p=x16, mode=normal */

    return SENSOR_OK;
}

sensor_status_t BMP280_Read(baro_data_t *out)
{
    uint8_t raw[6];
    bmp_read(REG_PRESS_MSB, raw, 6);

    /* 20-bit raw values */
    int32_t adc_P = (int32_t)(((uint32_t)raw[0] << 12) |
                               ((uint32_t)raw[1] << 4)  |
                               ((uint32_t)raw[2] >> 4));
    int32_t adc_T = (int32_t)(((uint32_t)raw[3] << 12) |
                               ((uint32_t)raw[4] << 4)  |
                               ((uint32_t)raw[5] >> 4));

    /* ── Bosch datasheet compensation (integer version) ────────────────── */
    int32_t t_fine;

    /* Temperature */
    int32_t var1 = ((((adc_T >> 3) - ((int32_t)calib.T1 << 1))) *
                    ((int32_t)calib.T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - (int32_t)calib.T1) *
                       ((adc_T >> 4) - (int32_t)calib.T1)) >> 12) *
                    (int32_t)calib.T3) >> 14;
    t_fine = var1 + var2;
    out->temp_c = (float)((t_fine * 5 + 128) >> 8) / 100.0f;

    /* Pressure */
    int64_t p_var1 = (int64_t)t_fine - 128000;
    int64_t p_var2 = p_var1 * p_var1 * (int64_t)calib.P6;
    p_var2 = p_var2 + ((p_var1 * (int64_t)calib.P5) << 17);
    p_var2 = p_var2 + (((int64_t)calib.P4) << 35);
    p_var1 = ((p_var1 * p_var1 * (int64_t)calib.P3) >> 8) +
              ((p_var1 * (int64_t)calib.P2) << 12);
    p_var1 = (((int64_t)1 << 47) + p_var1) * ((int64_t)calib.P1) >> 33;

    if (p_var1 == 0) {
        out->pressure_pa = 0.0f;
        return SENSOR_OK;
    }

    int64_t p = 1048576 - adc_P;
    p = (((p << 31) - p_var2) * 3125) / p_var1;
    p_var1 = ((int64_t)calib.P9 * (p >> 13) * (p >> 13)) >> 25;
    p_var2 = ((int64_t)calib.P8 * p) >> 19;
    p = ((p + p_var1 + p_var2) >> 8) + ((int64_t)calib.P7 << 4);

    out->pressure_pa = (float)p / 256.0f;
    return SENSOR_OK;
}
