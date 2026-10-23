# Learning

*Authors: Aman Sharma · ViTachyon Robotics, IIIT Delhi*

This folder shows how the project got to the final product: the questions asked along the way, the small test programs used to answer them, and what each one taught.

Everything here is for understanding and debugging. The code that actually ran on the device and the robot is in [`../final_product`](../final_product).

## Path through the folder

| # | Folder | Question it answers | Needs |
| --- | --- | --- | --- |
| 01 | `01_i2c_scanner` | Is the BNO085 wired correctly and visible on I²C? | ESP32 + IMU |
| 02 | `02_bno085_rotation_vectors` | Which orientation report should we use? | ESP32 + IMU |
| 03 | `03_serial_quaternion_reader` | Is the stream on the laptop fast, clean and normalised? | ESP32 + IMU |
| 04 | `04_quaternion_math` | How do quaternions work, and what do our fixed corrections do? | Nothing |
| 05 | `05_why_imu_cannot_give_position` | Why not get position from the IMU too? | Nothing |
| 06 | `06_mouse_control_pad` | How do we set position by hand without leaving the robot's reach? | Nothing |
| 07 | `07_rtde_connection_check` | Can the laptop talk to the UR7e, and is it ready? | UR7e on the network |
| 08 | `08_genesis_first_scene` | Do Genesis and the robot model load and solve IK? | GPU recommended |
| 09 | `09_aruco_position_plan` | How will we get position next? | Camera |

Folders 04, 05 and 06 run on any laptop with no hardware. Their tests run with:

```bash
cd learning/04_quaternion_math && python3 -m unittest -v
cd learning/06_mouse_control_pad && python3 -m unittest -v
```

## What each step taught

### 01 · I²C scanner
If the BNO085 does not answer at `0x4A` or `0x4B`, nothing later will work. Ruling out wiring first saves hours of chasing code bugs. This lesson is also why the final firmware prints a `FATAL:` line forever instead of hanging silently.

### 02 · Rotation Vector vs Game Rotation Vector
The BNO085 offers an orientation that uses the magnetometer (absolute north) and one that does not. Near a steel robot arm, motors and laptops, the magnetometer is pulled around, and the yaw wanders. The **Game Rotation Vector** ignores the magnetometer. Its yaw is only relative to power-up, but it stays steady. For teleoperation, steady matters more than knowing true north, so the final firmware uses it.

### 03 · Serial quaternion reader
Before the simulation or the robot depends on the stream, check it on its own: how many messages per second, whether any lines are garbled, and whether `|q|` stays at 1.0. This step also settled the line format, `w,x,y,z` with status lines mixed in, which both final hosts parse.

### 04 · Quaternion math and mount correction
The biggest time sink of the project. The IMU sits upright in the handle, Genesis has its own world frame, and the UR's tool frame is different again. Getting "tilt the device left" to mean "tilt the tool left" took a chain of fixed rotations, found partly by reasoning and partly by trial.

`mount_correction_explorer.py` runs both final chains, the simulation one and the real-robot one, on known test tilts with no hardware. It shows two things:

- Each chain moves the tool by exactly the angle the device moved. The corrections only re-map axes; they never distort motion.
- The simulation and the real robot need **different** chains, because the simulated UR10's frames and the real UR7e's base and tool frames do not line up the same way.

Lessons: always write quaternions in one fixed order (`w,x,y,z` here), remember that `q` and `-q` are the same rotation, use Euler angles only for printing, and keep in mind that the order of multiplication changes the result.

### 05 · Why the IMU cannot give position
`imu_drift_demo.py` integrates the accelerometer of a device that never moves. With a small, realistic bias, the position estimate is about 1 m off after 10 s and 9 m off after 30 s. That result ruled out IMU-only position and led to the camera plan in 09.

### 06 · Mouse control pad and reach guardrail
While position tracking was not ready, position came from the mouse. The guardrail clamps every target between 0.25 m and 1.30 m from the shoulder and keeps its direction, so the target slides along the edge of the reachable space instead of jumping. It is tested in `test_reach_guardrail.py`.

### 07 · RTDE connection check
A read-only script that confirms the robot is reachable and in `NORMAL` safety mode, and prints the TCP pose as both a rotation vector and a quaternion. Running it before every session is far safer than finding a problem with the arm already moving.

### 08 · First Genesis scene
The smallest script that loads the arm and moves it with IK. It isolated problems with CUDA, the USD asset and link names before the serial and UI threads were added.

### 09 · ArUco position plan
The next stage. See its own [README](09_aruco_position_plan/README.md).

## Setup for these scripts

```bash
pip install -r ../requirements.txt
```

For the `.ino` sketches: Arduino IDE with the ESP32 boards package and the SparkFun BNO080 library, exactly as for the final firmware.
