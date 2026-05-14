/**
 * @file    main.c
 * @brief   FreeRTOS Sensor Fusion Firmware
 *          Reads MPU6050 (IMU) over I2C and BMP280 (pressure/temp) over SPI,
 *          fuses orientation using a complementary filter, and streams
 *          JSON packets over UART.
 *
 * Target:  STM32F103C8T6 (Blue Pill)
 * Author:  Dev Aryan
 */

#include "main.h"
#include "i2c_driver.h"
#include "spi_driver.h"
#include "mpu6050.h"
#include "bmp280.h"
#include "fusion.h"
#include "uart_driver.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "timers.h"

/* ── FreeRTOS handles ─────────────────────────────────────────────────── */
static QueueHandle_t xImuQ    = NULL;
static QueueHandle_t xBaroQ   = NULL;
static QueueHandle_t xFusionQ = NULL;

/* ── Private prototypes ───────────────────────────────────────────────── */
static void vImuTask(void *pv);
static void vBaroTask(void *pv);
static void vFusionTask(void *pv);
static void vOutputTask(void *pv);
static void SystemClock_Config(void);

/* ════════════════════════════════════════════════════════════════════════
 * main
 * ════════════════════════════════════════════════════════════════════════ */
int main(void)
{
    HAL_Init();
    SystemClock_Config();

    /* Init buses and sensors */
    I2C_Driver_Init();
    SPI_Driver_Init();
    UART_Driver_Init(115200);

    if (MPU6050_Init() != SENSOR_OK) {
        /* Blink error LED — sensor not responding */
        while (1) { HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); HAL_Delay(200); }
    }
    if (BMP280_Init() != SENSOR_OK) {
        while (1) { HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); HAL_Delay(500); }
    }

    UART_Driver_Print("{\"event\":\"boot\",\"fw\":\"sensor-fusion-v1.0\"}\r\n");

    /* Queues */
    xImuQ    = xQueueCreate(4, sizeof(imu_data_t));
    xBaroQ   = xQueueCreate(4, sizeof(baro_data_t));
    xFusionQ = xQueueCreate(4, sizeof(fusion_output_t));

    configASSERT(xImuQ && xBaroQ && xFusionQ);

    /* Tasks */
    xTaskCreate(vImuTask,    "IMU",    256, NULL, 4, NULL);
    xTaskCreate(vBaroTask,   "BARO",   256, NULL, 3, NULL);
    xTaskCreate(vFusionTask, "FUSION", 512, NULL, 2, NULL);
    xTaskCreate(vOutputTask, "OUT",    256, NULL, 1, NULL);

    vTaskStartScheduler();
    while (1);
}

/* ════════════════════════════════════════════════════════════════════════
 * IMU Task — 200 Hz
 * Reads MPU6050 accel + gyro, pushes raw to fusion queue.
 * ════════════════════════════════════════════════════════════════════════ */
static void vImuTask(void *pv)
{
    (void)pv;
    imu_data_t imu;
    TickType_t xLast = xTaskGetTickCount();

    for (;;) {
        if (MPU6050_Read(&imu) == SENSOR_OK) {
            xQueueSend(xImuQ, &imu, 0);
        }
        vTaskDelayUntil(&xLast, pdMS_TO_TICKS(5));   /* 200 Hz */
    }
}

/* ════════════════════════════════════════════════════════════════════════
 * Barometer Task — 10 Hz
 * Reads BMP280 over SPI, converts raw to Pa and °C, pushes to queue.
 * ════════════════════════════════════════════════════════════════════════ */
static void vBaroTask(void *pv)
{
    (void)pv;
    baro_data_t baro;
    TickType_t xLast = xTaskGetTickCount();

    for (;;) {
        if (BMP280_Read(&baro) == SENSOR_OK) {
            xQueueSend(xBaroQ, &baro, 0);
        }
        vTaskDelayUntil(&xLast, pdMS_TO_TICKS(100));  /* 10 Hz */
    }
}

/* ════════════════════════════════════════════════════════════════════════
 * Fusion Task — 200 Hz
 * Pulls IMU data, runs complementary filter for pitch/roll,
 * merges latest baro reading, pushes fused output.
 * ════════════════════════════════════════════════════════════════════════ */
static void vFusionTask(void *pv)
{
    (void)pv;
    imu_data_t    imu;
    baro_data_t   baro   = {0};
    fusion_output_t out  = {0};

    for (;;) {
        /* Block on IMU — it drives the fusion rate */
        if (xQueueReceive(xImuQ, &imu, portMAX_DELAY) == pdPASS) {
            /* Drain latest baro (non-blocking — it updates slower) */
            xQueueReceive(xBaroQ, &baro, 0);

            /* Run complementary filter */
            Fusion_Update(&imu, &baro, &out);

            xQueueSend(xFusionQ, &out, 0);
        }
    }
}

/* ════════════════════════════════════════════════════════════════════════
 * Output Task — drains fusion queue, emits JSON over UART
 * ════════════════════════════════════════════════════════════════════════ */
static void vOutputTask(void *pv)
{
    (void)pv;
    fusion_output_t out;
    char buf[OUTPUT_BUF_LEN];

    for (;;) {
        if (xQueueReceive(xFusionQ, &out, pdMS_TO_TICKS(20)) == pdPASS) {
            snprintf(buf, sizeof(buf),
                "{\"t\":%lu,\"pitch\":%.2f,\"roll\":%.2f,"
                "\"temp\":%.1f,\"pres\":%.1f}\r\n",
                (unsigned long)out.timestamp_ms,
                out.pitch_deg, out.roll_deg,
                out.temp_c, out.pressure_pa / 100.0f);
            UART_Driver_Print(buf);
        }
    }
}

static void SystemClock_Config(void)
{
    /* 72 MHz via PLL from HSE 8 MHz — configured via CubeMX */
}
