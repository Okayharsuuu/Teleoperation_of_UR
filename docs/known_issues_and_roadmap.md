# Known issues and roadmap

*Authors: Aman Sharma · ViTachyon Robotics, IIIT Delhi*

## Known issues

**The arm passes through the table in simulation.** Joint angles are written straight into the arm every frame with `set_dofs_position`, which skips collision handling. Driving the arm through joint position control, so the physics engine is involved, should fix this.

**The arm sometimes changes wrist configuration on its own.** Inverse kinematics can jump between solutions (elbow up/down, wrist flipped) when the target is near a singularity or a branch boundary. Seeding IK with the previous joint angles and rejecting large joint jumps would keep it on one branch.

**No serial reconnect in the simulation.** If the ESP32 cable drops, the simulation keeps the last quaternion and never reconnects. The RTDE script already has a reconnecting reader that could be reused here.

**Orientation is relative to power-up.** The Game Rotation Vector has no absolute heading, so "straight ahead" is wherever the device pointed when it booted. A tare button or a "zero now" key that stores an offset quaternion would make the starting pose repeatable.

**Simulation uses a UR10 model.** A UR7e model was not available when the simulation was built, so reach and joint limits in the simulation do not match the real arm.

## Roadmap

1. Apply full physics in the simulation and check how the arm behaves.
2. Wrap the IMU stream and control in a ROS 2 node for integration with the UR driver.
3. Estimate position with ArUco markers and the RealSense D435i ([plan](../learning/09_aruco_position_plan/README.md)), or a better method if one emerges.
4. Fully control the UR7e, both position and orientation, from the handheld device.
5. Add force feedback to the device.
