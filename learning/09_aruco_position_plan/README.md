# 09 · Position with ArUco: the plan

The IMU gives orientation, but it cannot give position (see [05](../05_why_imu_cannot_give_position)). The plan for position is to look at the device with a camera.

## Idea

- An **Intel RealSense D435i** watches the workspace.
- **Table markers** (IDs 20–23) fixed around the work area define the workspace frame.
- **Sleeve markers** (IDs 0–7) sit on the eight faces of the octagonal sleeve on top of the probe.
- The camera estimates the pose of whichever sleeve markers it sees, relative to the table markers. That gives the probe's position in the workspace frame, which can then replace the mouse pad.

## Why an octagonal sleeve

A single marker on the device disappears as soon as the hand turns it away or covers it. With eight faces, at least one face, and usually two, points toward the camera at almost any wrist angle. When two markers are visible their estimates can be averaged, which also reduces jitter.

## What is here

| File | Purpose |
| --- | --- |
| `generate_sleeve_markers.py` | Makes the 8 sleeve + 4 table markers and an A4 print sheet at true size |
| `aruco_detect_test.py` | Live detection on any camera, with per-marker distance once intrinsics are given |

Both use `DICT_4X4_50`. Its large cells stay readable on small markers and at a distance.

## Steps still to do

1. Print the markers and fix them to the sleeve faces and the table.
2. Get the D435i colour intrinsics from `pyrealsense2` instead of passing them by hand.
3. Express sleeve marker poses in the table-marker frame, then offset each one from its face to the probe tip using the CAD dimensions.
4. Fuse: camera for position, IMU for orientation. The camera also gives a slow orientation reference that could correct the IMU's yaw drift.
5. Replace the mouse pad input in the simulation, then on the real arm.
