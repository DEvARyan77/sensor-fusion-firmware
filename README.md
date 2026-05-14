# FreeRTOS Sensor Fusion Firmware

STM32F103 firmware that reads an MPU6050 IMU (I2C) and BMP280 barometer (SPI), fuses pitch/roll using a complementary filter, and streams JSON telemetry over UART at 200 Hz.

## Architecture

```
vImuTask (200Hz) ──── xImuQ ────┐
                                 ├──> vFusionTask ──> xFusionQ ──> vOutputTask ──> UART JSON
vBaroTask (10Hz) ──── xBaroQ ───┘
```

Four FreeRTOS tasks:

| Task | Rate | Priority | Role |
|------|------|----------|------|
| IMU | 200 Hz | 4 | MPU6050 burst read over I2C, scaled to g and °/s |
| BARO | 10 Hz | 3 | BMP280 read over SPI, Bosch compensation formulas |
| FUSION | 200 Hz | 2 | Complementary filter (α=0.98) → pitch/roll |
| OUTPUT | drain | 1 | Formats and sends JSON over UART |

## Complementary Filter

```
angle[n] = 0.98 * (angle[n-1] + gyro * dt) + 0.02 * accel_angle
```

- Gyroscope integrates fast motion accurately but drifts over time
- Accelerometer gives absolute angle but is noisy under vibration
- Blend with α=0.98 gives ~2.5 s drift correction time constant

## Drivers Written From Scratch

- **MPU6050** — 14-byte burst I2C read, register-level config (DLPF, sample rate divider, sensitivity)
- **BMP280** — SPI with software CS, OTP calibration readout, full Bosch 64-bit integer compensation
- **I2C** — 400 kHz fast mode on I2C1 (PB6/PB7)
- **SPI** — SPI1 at ~4.5 MHz, software CS on PA4

## Hardware

- **Board:** STM32F103C8T6 (Blue Pill)
- **IMU:** MPU6050 on PB6 (SCL), PB7 (SDA)
- **Baro:** BMP280 on PA5 (SCK), PA6 (MISO), PA7 (MOSI), PA4 (CS)
- **UART:** USART1 on PA9 (TX) at 115200 baud

## UART Output (JSON)

```json
{"t":1024,"pitch":-2.34,"roll":0.87,"temp":28.4,"pres":1013.2}
{"t":1029,"pitch":-2.31,"roll":0.89,"temp":28.4,"pres":1013.2}
```

## Build

```bash
make -j4
make flash
```

## Dependencies

- STM32CubeF1 HAL
- FreeRTOS v10+
- arm-none-eabi-gcc, libm (-lm for math.h)
