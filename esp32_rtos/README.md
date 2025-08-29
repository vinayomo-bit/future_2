# ESP32 (WROOM) + FreeRTOS drive stack for WRO Future Engineers

This refactor splits your existing single-loop Arduino sketch into FreeRTOS tasks on ESP32:

- Sensor Task: reads TF-Luna L/R (UART), TF-Luna Front (I2C), BNO055 heading.
- Control Task: state machine (straight/turn/finish), computes target heading and PID.
- Actuator Task: drives motor pins and servo.
- Telemetry Task: prints concise status at ~10 Hz.

Raspberry Pi remains responsible for vision.

## Pins (adapt as needed)
- TF-Luna Left (UART1): RX=18, TX=19
- TF-Luna Right (UART2): RX=17, TX=16
- TF-Luna Front (I2C): SDA=21, SCL=22, addr 0x10
- BNO055 on same I2C bus
- Servo: GPIO 12
- Motor: mf=27 (forward), mb=14 (back), ME=32 (enable/PWM)

## Build
- Board: ESP32 Dev Module
- Core: esp32 by Espressif >= 2.0.11
- PSRAM: Disabled
- Partition: default

## Notes
- The tasks communicate via a shared struct protected by a mutex; timing is handled with vTaskDelayUntil to get stable rates.
- PID runs at 100 Hz; sensors at 50 Hz; telemetry at 10 Hz.
- Motor enable (ME) is PWM via ledc to allow speed control.

