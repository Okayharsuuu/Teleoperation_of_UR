# UR7e control over RTDE

`imu_rtde_control.py` drives the real UR7e's tool orientation from the haptic device. No ROS is needed. It talks to the robot directly through [ur_rtde](https://sdurobotics.gitlab.io/ur_rtde/).

## What it does

- On start it reads the robot's current TCP pose and **locks the position**. Only the orientation follows the device.
- A background thread reads IMU quaternions from serial and reconnects on its own if the cable drops.
- A 500 Hz loop turns the IMU quaternion into a target orientation, then moves the commanded orientation toward it with a proportional controller. The speed is capped at 1 rad/s and small errors under 0.005 rad are ignored, so sensor jitter does not reach the arm.
- The result is sent with `servoL()`.
- On Ctrl+C it calls `servoStop()` and `stopScript()` before exiting.

## Safety first

This moves a real industrial arm. Before running against the robot:

- Keep the teach pendant's emergency stop within reach.
- Clear the space around the tool and the arm.
- Run with `--dry-run` first and watch the printed quaternions while you tilt the device.
- Start with the device held in its neutral pose, because the arm rotates toward the device's orientation the moment the loop starts.

## Robot-side setup

1. Power on the robot and release the brakes.
2. Enable **Remote Control** in settings and switch the pendant to **Remote** mode.
3. Give the robot a static IP reachable from the laptop. The script uses `192.168.1.10`. Edit `ROBOT_IP` if yours differs.

## Laptop-side setup

```bash
pip install ur_rtde pyserial numpy
python3 -c "import rtde_control, rtde_receive; print('rtde is installed')"
```

The script opens `/dev/imu_esp32`, a fixed name for the ESP32 created by a udev rule. This stops the port from moving between `ttyUSB0` and `ttyUSB1` across reboots. To set it up:

```bash
sudo cp 99-imu-esp32.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/imu_esp32
```

Open the rules file first and keep the line that matches your board's USB chip (`lsusb` tells you which). You can also skip this step and set `SERIAL_PORT = "/dev/ttyUSB0"` in the script.

## Run

```bash
# No robot needed. Checks the serial link and the orientation math.
python3 imu_rtde_control.py --dry-run

# Real robot
python3 imu_rtde_control.py
```

Once a second it prints the target, commanded and actual quaternions, plus requested vs actual angular speed. That makes lag or a wrong axis easy to spot.

## Tuning

| Constant | Value | Meaning |
| --- | --- | --- |
| `CONTROL_HZ` | 500 | Loop rate, matching the e-Series RTDE rate |
| `ANGULAR_GAIN` | 6.0 | How hard the command chases the IMU |
| `MAX_ANGULAR_SPEED_RAD_S` | 1.0 | Hard cap on wrist rotation speed |
| `DEADBAND_RAD` | 0.005 | Ignore errors smaller than this |
| `SERVO_LOOKAHEAD_TIME` | 0.03 | `servoL` smoothing, 0.03 to 0.2 s |
| `SERVO_GAIN` | 800 | `servoL` proportional gain, 100 to 2000 |

The orientation mapping in `compute_robot_quat()` differs from the simulation's. The real robot's base frame and tool flange convention needed an extra 90° X rotation, a Y/Z swap and two 180° flips. [`../../docs/orientation_pipeline.md`](../../docs/orientation_pipeline.md) walks through it.
