# Firmware: ESP32 + BNO085

`esp32_bno085_stream/esp32_bno085_stream.ino` reads the BNO085 over I²C and streams its fused orientation as a quaternion over USB serial.

## What it does

The sketch enables the IMU's **Game Rotation Vector** report. This is the sensor's own fusion of gyroscope and accelerometer data. It does not use the magnetometer, so it is not thrown off by the steel and motors around a robot arm. The trade-off is that yaw is relative to wherever the device was pointing at power-up, not to magnetic north.

Each new report is printed as `w,x,y,z` at 115200 baud.

The sketch also handles failure loudly instead of hanging silently:

- If the BNO085 is not found at boot, it prints a `FATAL:` line every second so you can tell a wiring fault from a dead port.
- If data stops for 3 seconds, it first re-enables the report. After three such stalls it re-initialises the I²C bus and the sensor.

## Wiring

| BNO085 pin | ESP32 pin |
| --- | --- |
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO 21 |
| SCL | GPIO 22 |

I²C runs at 400 kHz. See [`../../docs/hardware.md`](../../docs/hardware.md) for photos.

## Build and flash

1. In Arduino IDE, install the **ESP32 boards** package (Boards Manager → "esp32" by Espressif).
2. Install the **SparkFun BNO080 Cortex Based IMU** library (Library Manager). It works with the BNO085.
3. Open `esp32_bno085_stream/esp32_bno085_stream.ino`, select your ESP32 board and port, and upload.
4. Open Serial Monitor at 115200. You should see the `BOOT:` lines followed by a steady stream of quaternions.

## Expected output

```
BOOT: ESP32 starting up...
BOOT: I2C initialized, attempting BNO085 begin()...
BOOT: BNO085 initialized successfully.
BOOT: Game rotation vector enabled. Streaming quaternion data now.
0.9998,0.0102,-0.0141,0.0035
0.9998,0.0101,-0.0142,0.0035
...
```
