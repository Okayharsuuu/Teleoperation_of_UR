# Simulation: Genesis + IMU teleoperation

`genesis_imu_teleop.py` rebuilds the lab workspace in the [Genesis](https://github.com/Genesis-Embodied-AI/Genesis) physics engine and lets the haptic device steer a simulated UR arm in real time.

## What you get

- A floor, back wall and two tables at the heights of the real setup.
- A UR arm on the first table, and the probe CAD on the second table as the target.
- The probe's **orientation** follows the physical IMU.
- The probe's **position** is set with the mouse on a small Tkinter pad.
- Every frame, the arm solves inverse kinematics to reach the probe's pose.

## Controls

| Input | Effect |
| --- | --- |
| Left-click + drag on the pad | Move the target in X / Y |
| Scroll wheel | Move the target in Z |
| Tilting the device | Rotates the probe and the arm's wrist |

Every mouse move passes through a spherical reach guardrail. The target is clamped between 0.25 m and 1.30 m from the robot base, so the arm is never asked for a pose it cannot reach.

## Threads

The script runs three things at once:

1. **Serial thread:** reads `w,x,y,z` lines from the ESP32 and keeps the latest quaternion.
2. **UI thread:** runs the Tkinter control pad.
3. **Main thread:** the Genesis loop. It applies the mount correction, solves IK and steps the scene.

If IK returns no solution or NaNs for a frame, the arm holds its last good joint angles instead of snapping.

## Requirements

- Linux with an NVIDIA GPU and CUDA (the script calls `gs.init(backend=gs.gpu)`).
- Python 3.10+, Genesis, NumPy, PySerial, Tkinter.

```bash
pip install genesis-world numpy pyserial
sudo apt install python3-tk
```

## Assets

Two model files must sit next to the script when you run it:

| File | Where it comes from |
| --- | --- |
| `Final_Probe_CAD.stl` | Already linked here from [`../cad/`](../cad) |
| `ur10_instanceable.usd` | UR10 USD from the NVIDIA Isaac Sim asset library. It is not redistributed here. |

The UR10 model was used because a UR7e model was not available at the time. The kinematics differ, so treat the simulated arm as a visual check of the orientation pipeline, not a reach study of the UR7e.

## Run

```bash
cd final_product/simulation
python3 genesis_imu_teleop.py
```

The serial port is set near the top of `telemetry_serial_receiver()` (`/dev/ttyUSB0`). Change it if your ESP32 enumerates differently.

## Known issues

- The arm can pass through the table. Joint positions are set directly every frame, so collisions are not enforced.
- The wrist can occasionally flip to a different IK branch and look misaligned.
- If the serial cable drops mid-session, the simulation keeps running on the last quaternion and does not reconnect.
