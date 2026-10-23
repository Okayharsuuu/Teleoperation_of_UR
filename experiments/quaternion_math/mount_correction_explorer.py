#!/usr/bin/env python3
"""mount_correction_explorer.py

The IMU sits upright inside the handle, but the robot's tool frame and the
simulation's world frame are laid out differently. Getting the device's
tilt to show up as the *same* tilt on the arm took a chain of fixed
rotations, found by trial and observation.

This script copies both chains exactly as they appear in final_product/
and shows what each does to a known input, with no hardware needed:

  sim  : final_product/simulation/genesis_imu_teleop.py  (robot_quat, cad_quat)
  rtde : final_product/ur_control/imu_rtde_control.py    (compute_robot_quat)

For each test tilt of the device it prints the resulting tool orientation
as a rotation vector and as the world direction the tool's Z axis points.
Change TESTS below to probe other poses.

    python3 mount_correction_explorer.py
"""

import math

import quaternions as Q

# ---------------------------------------------------------------------
# Chains copied verbatim from the final scripts
# ---------------------------------------------------------------------
mul = Q.multiply


def sim_chain(raw):
    q_90_roll = [0.7071, 0.7071, 0.0, 0.0]
    q_180_roll_flip = [0.0, 1.0, 0.0, 0.0]
    q_v2h = mul(q_90_roll, q_180_roll_flip)
    mapped = mul(raw, q_v2h)
    mapped[1] = -mapped[1]
    mapped[2] = -mapped[2]

    robot_mapped = list(mapped)
    robot_mapped[1] = -robot_mapped[1]
    base_robot = mul(robot_mapped, [0.7071, 0.0, 0.7071, 0.0])
    robot_quat = mul([0.0, 1.0, 0.0, 0.0], base_robot)

    cad_quat = mul(mapped, [0.0, 0.0, 1.0, 0.0])
    return robot_quat, cad_quat


def rtde_chain(raw):
    mapped = mul(raw, [1.0, 0.0, 0.0, 0.0])
    mapped[1] = -mapped[1]
    robot_mapped = list(mapped)
    robot_mapped[1] = -robot_mapped[1]
    base_robot = mul(robot_mapped, [0.7071, 0.0, 0.7071, 0.0])
    robot_quat = mul([0.0, 1.0, 0.0, 0.0], base_robot)
    rotated = mul([0.7071068, 0.7071068, 0.0, 0.0], robot_quat)
    w, x, y, z = rotated
    swapped = [w, x, z, y]
    z_flipped = mul(swapped, [0.0, 0.0, 0.0, 1.0])
    return mul(z_flipped, [0.0, 0.0, 1.0, 0.0])


# ---------------------------------------------------------------------
# Test inputs: device tilted about each of its own axes
# ---------------------------------------------------------------------
TILT_DEG = 20
TESTS = [("neutral", [1, 0, 0], 0)] + [
    (f"{sgn}{TILT_DEG} deg about sensor {name}", axis, s * TILT_DEG)
    for name, axis in (("X", [1, 0, 0]), ("Y", [0, 1, 0]), ("Z", [0, 0, 1]))
    for sgn, s in (("+", 1), ("-", -1))
]


def describe(q):
    q = Q.normalize(q)
    rv = Q.to_rotvec(q)
    tool_z = Q.rotate_vector(q, [0, 0, 1])
    return (
        f"rotvec=[{rv[0]:+.2f} {rv[1]:+.2f} {rv[2]:+.2f}]  "
        f"tool Z -> [{tool_z[0]:+.2f} {tool_z[1]:+.2f} {tool_z[2]:+.2f}]"
    )


def main():
    neutral = [1.0, 0.0, 0.0, 0.0]
    sim_n, _ = sim_chain(list(neutral))
    rtde_n = rtde_chain(list(neutral))

    for label, axis, deg in TESTS:
        raw = Q.from_axis_angle(axis, math.radians(deg))
        sim_r, sim_cad = sim_chain(list(raw))
        rtde_r = rtde_chain(list(raw))

        print(f"\n== device {label}")
        print(f"   sim  arm   {describe(sim_r)}   moved {math.degrees(Q.angle_between(sim_n, sim_r)):5.1f} deg")
        print(f"   sim  probe {describe(sim_cad)}")
        print(f"   rtde arm   {describe(rtde_r)}   moved {math.degrees(Q.angle_between(rtde_n, rtde_r)):5.1f} deg")

    print(
        "\nEvery 'moved' value should equal the input tilt. If it does, the chain only"
        "\nre-maps axes and never scales or distorts the motion, which is what we want."
    )


if __name__ == "__main__":
    main()
