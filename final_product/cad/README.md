# Probe CAD

`Final_Probe_CAD.stl` is the haptic device housing. It is shaped to closely match the real USD probe, with an octagonal sleeve added on top.

## Design notes

- The handle is a two-part shell: a base with standoffs for the ESP32 and BNO085, and a lid closed with screws.
- The octagonal sleeve carries ArUco markers on its faces. With eight faces, at least one or two markers stay visible to the camera from almost any angle. This is the groundwork for camera-based position tracking.
- The USB cable exits at the bottom of the sleeve.
- Units are millimetres. The simulation loads it with a scale of `0.001`.

## Status

This is the first and only design so far. It works, but it has some known issues.

| | |
| --- | --- |
| ![Front](../../docs/images/cad/housing_front.png) | ![Isometric](../../docs/images/cad/probe_isometric.png) |
| ![Base with mounts](../../docs/images/cad/housing_base_mounts.png) | ![Lid inside](../../docs/images/cad/housing_lid_inside.png) |
