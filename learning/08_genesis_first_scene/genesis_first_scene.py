#!/usr/bin/env python3
"""genesis_first_scene.py

Smallest useful Genesis script for this project: load the UR arm, then
sweep its tool target in a slow circle using inverse kinematics.
No IMU, no mouse.

It was the stepping stone to the full simulation. Use it to check that
Genesis, CUDA and the robot model load correctly before adding the serial
and UI threads.

It uses the same Genesis calls as final_product/simulation/genesis_imu_teleop.py.

    python3 genesis_first_scene.py
    python3 genesis_first_scene.py --cpu     # no NVIDIA GPU
"""

import argparse
import math

import genesis as gs

ROBOT_USD = "ur10_instanceable.usd"   # same asset as the final simulation
EE_LINK = "/ur10/ee_link"
TOOL_DOWN = [0.0, 0.0, 1.0, 0.0]       # 180 deg about Y: tool pointing down


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cpu", action="store_true")
    args = ap.parse_args()

    gs.init(backend=gs.cpu if args.cpu else gs.gpu)

    scene = gs.Scene(
        sim_options=gs.options.SimOptions(dt=0.01),
        viewer_options=gs.options.ViewerOptions(
            camera_pos=(2.5, -2.0, 1.8), camera_lookat=(0.0, 0.0, 0.5), camera_fov=45
        ),
        show_viewer=True,
    )
    scene.add_entity(gs.morphs.Plane())
    robot = scene.add_entity(
        gs.morphs.USD(file=ROBOT_USD, pos=(0, 0, 0), fixed=True, requires_jac_and_IK=True)
    )
    scene.build()

    ee = robot.get_link(EE_LINK)
    print("DOF count:", robot.n_dofs)

    t = 0.0
    radius, height = 0.25, 0.5
    while True:
        try:
            target = [0.6, radius * math.cos(t), height + radius * math.sin(t)]
            q = robot.inverse_kinematics(link=ee, pos=target, quat=TOOL_DOWN)
            robot.set_dofs_position(q)
            scene.step()
            t += 0.01
        except KeyboardInterrupt:
            break
        except gs.GenesisException:
            break   # viewer closed


if __name__ == "__main__":
    main()
