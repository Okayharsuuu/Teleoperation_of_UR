# Orientation pipeline

*Authors: Aman Sharma · ViTachyon Robotics, IIIT Delhi*

All quaternions are `[w, x, y, z]`, scalar first. `A ⊗ B` is the Hamilton product. Every constant below is checked against its name in [`learning/04_quaternion_math/test_quaternions.py`](../learning/04_quaternion_math/test_quaternions.py).

## The problem

The BNO085 is mounted upright inside the handle. With the device held naturally, the sensor's axes do not line up with the simulation's world axes or with the robot's tool axes. Feeding the raw quaternion straight to the arm makes the tool tilt the wrong way, mirror the motion, or point sideways.

The fix is a fixed set of rotations applied to every sample. They only re-map axes. They do not change how far the tool turns, which `mount_correction_explorer.py` confirms by showing a 20° device tilt always produces a 20° tool rotation.

## Simulation chain (`genesis_imu_teleop.py`)

**1. Upright mount to horizontal.**

```
q_90_roll        = [0.7071, 0.7071, 0, 0]   90° about X
q_180_roll_flip  = [0, 1, 0, 0]             180° about X
q_v2h            = q_90_roll ⊗ q_180_roll_flip   (net −90° about X)
mapped           = raw ⊗ q_v2h
```

**2. Direction fix.** Negate x and y so the on-screen motion is not mirrored.

```
mapped.x = −mapped.x
mapped.y = −mapped.y
```

**3a. Probe CAD.**

```
cad_quat = mapped ⊗ [0, 0, 1, 0]            180° about Y: probe points down
```

**3b. Arm.** The arm's red (X) axis turned the opposite way to the CAD's, so x is flipped back. Then the tool is pointed down, and the wrist is flipped.

```
robot_mapped   = mapped with x negated
base           = robot_mapped ⊗ [0.7071, 0, 0.7071, 0]   90° about Y
robot_quat     = [0, 1, 0, 0] ⊗ base                     180° about X (wrist)
```

`robot_quat` goes to `robot.inverse_kinematics()` together with the mouse target position.

## Real UR7e chain (`imu_rtde_control.py`)

The real robot's base and tool frames did not match the simulated arm's, so this chain was retuned on the hardware.

```
mapped         = raw                         (no upright correction here)
mapped.x       = −mapped.x
robot_mapped   = mapped with x negated       (the two flips cancel)
base           = robot_mapped ⊗ [0.7071, 0, 0.7071, 0]
robot_quat     = [0, 1, 0, 0] ⊗ base
rotated        = [0.7071068, 0.7071068, 0, 0] ⊗ robot_quat     90° about X
swapped        = [w, x, z, y]                                  swap Y and Z
z_flipped      = swapped ⊗ [0, 0, 0, 1]                        180° about Z
final          = z_flipped ⊗ [0, 0, 1, 0]                      180° about Y
```

`final` is the target orientation. The control loop does not jump to it. Each step:

```
error   = target ⊗ conj(commanded)
ω       = axis(error) · min(angle(error) · 6.0, 1.0 rad/s)     (0 if |ω| < 0.005)
commanded ← normalize([1, ω·dt/2] ⊗ commanded)
servoL([fixed_xyz, rotvec(commanded)])
```

### A note on sign flips and the Y/Z swap

Multiplying by a fixed quaternion is a pure change of frame. Negating or swapping individual components is different. Negating **two** vector components, as the sim's step 2 does, still equals a rotation (180° about the third axis). Negating **one** component, or swapping two, mirrors the rotation axis while keeping the angle. The result is still a valid rotation each frame, and the tilt amount is preserved, but the mapping as a whole becomes a mirror image of the device's motion rather than a plain re-orientation.

Both arm chains contain one such mirror: the sim arm through its net single-axis flip, and the real arm through the Y/Z swap. They were tuned by watching the arm and matching the device, so they give the intended feel in practice. If an axis ever feels reversed after a hardware change, this is the first place to look. A cleaner long-term fix is to measure the sensor-to-tool frame once and replace the flips with one fixed rotation.

## Practical rules learned

- Fix one component order (`w,x,y,z`) across firmware, Python and Genesis. ur_rtde uses rotation vectors, so convert at the boundary only.
- `q` and `−q` are the same rotation. Before taking `acos(w)`, flip the sign so `w ≥ 0`, or the robot can take the long way round.
- Normalise after every integration step.
- Use Euler angles for printing only.
- Order matters: `raw ⊗ C` rotates about the sensor's own axes, and `C ⊗ raw` rotates about the world axes.
