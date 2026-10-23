# IMU-Driven Teleoperation of a UR Robotic Arm

A handheld haptic device that controls a Universal Robots **UR7e** in real time. Tilt the device, and the robot's tool tilts with it. The same device also drives a GPU-accelerated **Genesis** simulation of the workspace, so the motion can be checked safely before it reaches the real arm.

Built during my summer internship at **ViTachyon Robotics, IIIT Delhi**.

<p align="center">
  <img src="docs/images/device/haptic_device_1.jpg" width="260" alt="Haptic device">
  &nbsp;
  <img src="docs/images/cad/housing_front.png" width="180" alt="Probe CAD">
</p>

## Demo videos

- [Teleoperating the UR7e with the haptic device (orientation)](https://drive.google.com/file/d/1P_gkoRZ4KSlZQ8y4YwEo9y8MPoyjA4Bf/view?usp=sharing)
- [Genesis simulation driven by the haptic device](https://drive.google.com/file/d/1c0KYNZYludbCki4D_3c0o-Dj10uZ86Ig/view?usp=sharing)

## What it does

The device is a 3D-printed copy of the real USD probe with a **BNO085 IMU** and an **ESP32** inside. The ESP32 streams the IMU's fused orientation as a quaternion over USB. On the laptop:

- **Simulation:** the orientation steers a probe model and a UR arm in Genesis. Position is set with the mouse, inside a reach guardrail, and the arm follows through inverse kinematics.
- **Real robot:** the orientation drives the UR7e's tool through `ur_rtde`, in a 500 Hz loop with speed limiting and a deadband. Position is held fixed.

Position from the device itself comes next, using ArUco markers on the octagonal sleeve and an Intel RealSense D435i.

## Repository layout

```
.
├── final_product/          What ran on the device and the robot
│   ├── firmware/           ESP32 + BNO085 quaternion stream
│   ├── simulation/         Genesis teleoperation scene
│   ├── ur_control/         UR7e orientation control over RTDE
│   └── cad/                Probe housing STL
├── learning/               How it got there: test scripts, experiments, lessons
│   ├── 01_i2c_scanner/
│   ├── 02_bno085_rotation_vectors/
│   ├── 03_serial_quaternion_reader/
│   ├── 04_quaternion_math/
│   ├── 05_why_imu_cannot_give_position/
│   ├── 06_mouse_control_pad/
│   ├── 07_rtde_connection_check/
│   ├── 08_genesis_first_scene/
│   └── 09_aruco_position_plan/
└── docs/                   Architecture, hardware, orientation math, roadmap, report
```

## Quick start

**1. Flash the device.** In Arduino IDE, install the ESP32 boards and the SparkFun BNO080 library, then upload `final_product/firmware/esp32_bno085_stream`. Wire it as below.

| BNO085 | ESP32 |
| --- | --- |
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO 21 |
| SCL | GPIO 22 |

**2. Check the stream.**

```bash
pip install -r requirements.txt
python3 learning/03_serial_quaternion_reader/serial_quaternion_reader.py --port /dev/ttyUSB0
```

**3. Run the simulation** (Linux + NVIDIA GPU; the UR10 USD asset is needed, see its README).

```bash
pip install genesis-world
cd final_product/simulation && python3 genesis_imu_teleop.py
```

**4. Drive the real arm.** Read [`final_product/ur_control/README.md`](final_product/ur_control/README.md) first.

```bash
python3 learning/07_rtde_connection_check/rtde_connection_check.py --ip 192.168.1.10
python3 final_product/ur_control/imu_rtde_control.py --dry-run
python3 final_product/ur_control/imu_rtde_control.py
```

## Approach

Orientation and position were treated as separate problems.

An IMU is excellent at orientation and poor at position, because integrating acceleration twice makes errors grow quickly ([demo](learning/05_why_imu_cannot_give_position)). So the IMU handles orientation only. Position will come from a camera tracking ArUco markers on an octagonal sleeve, which keeps at least one marker in view however the device is turned.

The hardest part was the **frame mapping**. The IMU sits upright in the handle, and the simulation and the robot each define their axes differently. A short chain of fixed rotations maps the device's motion onto the tool. It is explained step by step in [docs/orientation_pipeline.md](docs/orientation_pipeline.md), and you can explore it without hardware in [learning/04_quaternion_math](learning/04_quaternion_math).

## Documentation

- [System architecture](docs/system_architecture.md)
- [Hardware and wiring](docs/hardware.md)
- [Orientation pipeline](docs/orientation_pipeline.md)
- [Known issues and roadmap](docs/known_issues_and_roadmap.md)
- [Original internship report](docs/report/IMU_Teleoperation_Report.docx)

## Status

| Part | State |
| --- | --- |
| IMU orientation streaming | Working, with auto-recovery |
| Simulation teleoperation | Working, with known collision and IK-branch issues |
| Real UR7e orientation control | Working over RTDE |
| Position from the device | Planned: ArUco + RealSense |
| ROS 2 integration | Planned |
| Force feedback | Planned |

## Authors

- **Aman Sharma**, B.Tech Materials Engineering, IIT Jodhpur
- **ViTachyon Robotics**, IIIT Delhi

## License

Copyright © 2026 Aman Sharma. All rights reserved. See [LICENSE](LICENSE).
