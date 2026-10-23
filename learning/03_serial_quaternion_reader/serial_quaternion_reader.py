#!/usr/bin/env python3
"""serial_quaternion_reader.py

Host-side check that the ESP32 stream is healthy, before anything else
depends on it. Reads `w,x,y,z` lines and once per second prints:

  - message rate (Hz)
  - how many lines were dropped as non-data (BOOT/WARN/RECOVER or garbage)
  - the quaternion norm (should stay very close to 1.0)
  - the orientation as yaw / pitch / roll in degrees

Usage:
    python3 serial_quaternion_reader.py --port /dev/ttyUSB0
    python3 serial_quaternion_reader.py --port /dev/ttyUSB0 --raw
"""

import argparse
import math
import time

import serial


def parse_quaternion(line):
    """Return [w, x, y, z] for a data line, or None for anything else."""
    parts = line.strip().split(",")
    if len(parts) != 4:
        return None
    try:
        return [float(p) for p in parts]
    except ValueError:
        return None


def quaternion_to_euler_deg(q):
    """ZYX (yaw, pitch, roll) in degrees from a [w, x, y, z] quaternion."""
    w, x, y, z = q
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    sinp = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.asin(sinp)
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    return math.degrees(yaw), math.degrees(pitch), math.degrees(roll)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--raw", action="store_true", help="also print every line")
    args = ap.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0.1)
    ser.reset_input_buffer()
    print(f"Listening on {args.port} @ {args.baud}. Ctrl+C to stop.\n")

    good = skipped = 0
    last_q = None
    t0 = time.time()

    try:
        while True:
            line = ser.readline().decode("utf-8", errors="ignore")
            if not line:
                continue
            if args.raw:
                print(line.rstrip())

            q = parse_quaternion(line)
            if q is None:
                skipped += 1
                if line.startswith(("BOOT", "WARN", "RECOVER", "FATAL")):
                    print(f"[device] {line.strip()}")
            else:
                good += 1
                last_q = q

            now = time.time()
            if now - t0 >= 1.0 and last_q is not None:
                rate = good / (now - t0)
                norm = math.sqrt(sum(v * v for v in last_q))
                yaw, pitch, roll = quaternion_to_euler_deg(last_q)
                print(
                    f"{rate:6.1f} Hz  skipped={skipped:3d}  |q|={norm:.4f}  "
                    f"yaw={yaw:7.1f}  pitch={pitch:6.1f}  roll={roll:7.1f}"
                )
                good = skipped = 0
                t0 = now
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        ser.close()


if __name__ == "__main__":
    main()
