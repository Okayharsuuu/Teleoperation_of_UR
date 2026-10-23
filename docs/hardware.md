# Hardware

*Authors: Aman Sharma · ViTachyon Robotics, IIIT Delhi*

## Components

| Part | Role |
| --- | --- |
| BNO085 9-axis IMU (GY-BNO08X breakout) | Fused orientation as a quaternion |
| ESP32 DevKit (ESP-WROOM-32) | Reads the IMU over I²C and streams to the laptop over USB |
| 3D-printed probe housing | Holds the electronics; shaped like the real USD probe, with an octagonal marker sleeve |
| Intel RealSense D435i | Planned camera for ArUco-based position tracking |
| Universal Robots UR7e | The arm being teleoperated |
| Laptop with NVIDIA GPU | Runs Genesis (CUDA) and the RTDE control loop |

## Wiring

| BNO085 | ESP32 |
| --- | --- |
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO 21 |
| SCL | GPIO 22 |

Power the BNO085 from 3V3, not VIN/5V. I²C runs at 400 kHz. The ESP32's USB cable both powers the device and carries the data.

| ESP32 I²C pins | BNO085 breakout |
| --- | --- |
| ![ESP32 pins](images/hardware/esp32_i2c_pins.png) | ![BNO085](images/hardware/bno085_breakout.jpg) |

## Housing

The housing has two parts. The base holds standoffs for the ESP32 and BNO085, and the lid closes it with screws. The IMU is mounted upright in the handle. That upright mounting is why the software needs a fixed mount correction before the orientation can be used ([orientation_pipeline.md](orientation_pipeline.md)).

| Base with mounts | Lid inside | Closed | Isometric |
| --- | --- | --- | --- |
| ![](images/cad/housing_base_mounts.png) | ![](images/cad/housing_lid_inside.png) | ![](images/cad/housing_front.png) | ![](images/cad/probe_isometric.png) |

The STL is in [`../final_product/cad`](../final_product/cad).

## Built device

| | | | |
| --- | --- | --- | --- |
| ![](images/device/haptic_device_1.jpg) | ![](images/device/haptic_device_2.jpg) | ![](images/device/haptic_device_3.jpg) | ![](images/device/haptic_device_4.jpg) |
