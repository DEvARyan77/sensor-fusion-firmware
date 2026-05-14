/**
 * @file  i2c_driver.c
 * @brief STM32 I2C1 driver — register-level read/write for sensor comms.
 *        PB6 = SCL, PB7 = SDA (400 kHz fast mode).
 */

#include "i2c_driver.h"
#include "stm32f1xx_hal.h"

static I2C_HandleTypeDef hi2c1;

typedef enum { I2C_OK = 0, I2C_ERR } i2c_status_t;

void I2C_Driver_Init(void)
{
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin   = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode  = GPIO_MODE_AF_OD;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    hi2c1.Instance             = I2C1;
    hi2c1.Init.ClockSpeed      = 400000;
    hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1     = 0;
    hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    HAL_I2C_Init(&hi2c1);
}

i2c_status_t I2C_Driver_WriteReg(uint8_t dev_addr, uint8_t reg, uint8_t *data, uint8_t len)
{
    return HAL_I2C_Mem_Write(&hi2c1, dev_addr << 1, reg,
                              I2C_MEMADD_SIZE_8BIT, data, len, 10) == HAL_OK
           ? I2C_OK : I2C_ERR;
}

i2c_status_t I2C_Driver_ReadReg(uint8_t dev_addr, uint8_t reg, uint8_t *data, uint8_t len)
{
    return HAL_I2C_Mem_Read(&hi2c1, dev_addr << 1, reg,
                             I2C_MEMADD_SIZE_8BIT, data, len, 10) == HAL_OK
           ? I2C_OK : I2C_ERR;
}
