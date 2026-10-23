# System architecture

*Authors: Aman Sharma · ViTachyon Robotics, IIIT Delhi*

## Pipeline

```
BNO085 ──I²C──▶ ESP32 ──USB serial "w,x,y,z"──▶ Laptop
                                                  │
                         ┌────────────────────────┴────────────────────────┐
                         ▼                                                 ▼
               Genesis simulation                               UR7e via ur_rtde
       mount correction → IK → GPU physics           mount correction → P-control → servoL
```

Physical sensor → orientation data → coordinate correction → inverse kinematics or servo command → simulated or real arm.

## Device side

The ESP32 initialises the BNO085 over I²C and enables the **Game Rotation Vector**, the sensor's own drift-resistant fusion of gyroscope and accelerometer. Each report goes out as one text line, `w,x,y,z`, at 115200 baud. Status lines (`BOOT:`, `WARN:`, `RECOVER:`, `FATAL:`) share the port and are ignored by the hosts. If reports stop, the firmware first re-enables the report and then re-initialises the bus.

## Simulation host

```mermaid
flowchart LR
    S[Serial thread<br/>latest quaternion] --> L
    U[Tkinter thread<br/>mouse → target x,y,z<br/>+ reach guardrail] --> L
    L[Main loop<br/>mount correction<br/>IK on UR arm<br/>update probe CAD<br/>scene.step]
```

- Orientation comes from the IMU, and position comes from the mouse pad.
- The same corrected quaternion splits two ways. One version drives the probe CAD, and the other gets an extra wrist flip before going to the arm's IK. This keeps the probe and the arm's tool visually in agreement.
- If IK fails for a frame, the arm holds its last good joint angles.

## Real-robot host

```mermaid
flowchart LR
    S[Serial thread<br/>auto-reconnect] --> L
    L[500 Hz loop<br/>IMU → target orientation<br/>error → capped angular velocity<br/>integrate commanded orientation] --> R[servoL<br/>position held fixed]
```

- Position is locked to wherever the tool was at start-up. Only orientation is teleoperated.
- The commanded orientation chases the IMU target with a proportional gain, a 1 rad/s speed cap and a small deadband. This filters jitter and stops the wrist from whipping round if the device is turned fast.
- `servoStop()` and `stopScript()` always run on exit.

## Why this split

Orientation and position were treated as two separate problems from the start. An IMU is good at orientation and bad at position (see [`learning/05`](../learning/05_why_imu_cannot_give_position)). Solving orientation first, with the mouse standing in for position, let the whole chain from device to real arm be proven before the harder position problem.
