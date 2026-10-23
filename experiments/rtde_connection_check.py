#!/usr/bin/env python3
"""rtde_connection_check.py

Read-only health check for the UR7e link. It never sends a motion command,
so it is safe to run while someone is near the arm.

Run this before imu_rtde_control.py whenever the setup changes (new
laptop, new cable, robot rebooted) to confirm that:

  1. ur_rtde is installed
  2. the robot answers at ROBOT_IP
  3. the robot is in NORMAL safety mode
  4. the TCP pose reads sensibly, and as what quaternion

    python3 rtde_connection_check.py --ip 192.168.1.10
    python3 rtde_connection_check.py --ip 192.168.1.10 --watch   # live pose
"""

import argparse
import math
import sys
import time

SAFETY_MODES = {
    1: "NORMAL", 2: "REDUCED", 3: "PROTECTIVE_STOP", 4: "RECOVERY",
    5: "SAFEGUARD_STOP", 6: "SYSTEM_EMERGENCY_STOP",
    7: "ROBOT_EMERGENCY_STOP", 8: "VIOLATION", 9: "FAULT",
}


def rotvec_to_quat(rv):
    a = math.sqrt(sum(v * v for v in rv))
    if a < 1e-12:
        return [1.0, 0.0, 0.0, 0.0]
    s = math.sin(a / 2) / a
    return [math.cos(a / 2), rv[0] * s, rv[1] * s, rv[2] * s]


def fmt(vals, n=3):
    return "[" + ", ".join(f"{v:+.{n}f}" for v in vals) + "]"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", default="192.168.1.10")
    ap.add_argument("--watch", action="store_true", help="print pose at 5 Hz")
    args = ap.parse_args()

    try:
        import rtde_receive
    except ImportError:
        print("[1/4] ur_rtde NOT installed:  pip install ur_rtde")
        sys.exit(1)
    print("[1/4] ur_rtde installed")

    try:
        r = rtde_receive.RTDEReceiveInterface(args.ip)
    except Exception as e:
        print(f"[2/4] could not reach robot at {args.ip}: {e}")
        print("      check the cable, the laptop's static IP, and that the robot is on")
        sys.exit(1)
    print(f"[2/4] connected to {args.ip}")

    mode = r.getSafetyMode()
    name = SAFETY_MODES.get(mode, "UNKNOWN")
    ok = "ok" if mode == 1 else "NOT ready for motion"
    print(f"[3/4] safety mode {mode} ({name}), {ok}")

    pose = r.getActualTCPPose()
    print(f"[4/4] TCP position (m)   {fmt(pose[:3])}")
    print(f"      TCP rotvec (rad)   {fmt(pose[3:])}")
    print(f"      TCP quat (wxyz)    {fmt(rotvec_to_quat(pose[3:]))}")
    print(f"      joints (deg)       {fmt([math.degrees(q) for q in r.getActualQ()], 1)}")

    if args.watch:
        print("\nWatching pose. Move the arm in freedrive to see it change. Ctrl+C to stop.")
        try:
            while True:
                p = r.getActualTCPPose()
                print(f"pos {fmt(p[:3])}  rotvec {fmt(p[3:])}")
                time.sleep(0.2)
        except KeyboardInterrupt:
            pass

    r.disconnect()


if __name__ == "__main__":
    main()
