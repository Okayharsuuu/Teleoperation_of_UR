# Final Product

*Authors: Aman Sharma · ViTachyon Robotics, IIIT Delhi*

This folder holds the code and CAD that actually ran during the project: the firmware inside the haptic device, the Genesis simulation, and the script that drove the real UR7e over RTDE.

These files are kept exactly as they were used. Experiments, test scripts and the reasoning behind the design live in [`../learning`](../learning).

```
final_product/
├── firmware/esp32_bno085_stream/   ESP32 sketch: BNO085 → quaternion over USB serial
├── simulation/                     Genesis scene: UR arm + probe driven by IMU + mouse
├── ur_control/                     Real UR7e orientation control through ur_rtde
└── cad/                            3D-printable probe housing (.stl)
```

## Order to bring it up

1. Flash the firmware and confirm quaternions are streaming ([firmware/README.md](firmware/README.md)).
2. Run the simulation to check that the probe and arm follow the device correctly ([simulation/README.md](simulation/README.md)).
3. Only then drive the real arm ([ur_control/README.md](ur_control/README.md)). Start with `--dry-run`.

## Data contract between the parts

The firmware prints one line per IMU report at 115200 baud:

```
w,x,y,z
```

Four comma-separated floats with 4 decimals, scalar first. Any line that does not split into exactly four numbers (boot messages, `WARN:`, `RECOVER:`) is ignored by both Python hosts, so status messages and data can share the same port.
