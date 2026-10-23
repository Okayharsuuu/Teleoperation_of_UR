#!/usr/bin/env python3
"""imu_rtde_control.py

Standalone control script - NO ROS2, NO MoveIt2, NO moveit_servo required.
Reads the IMU orientation stream directly over serial and drives the UR7e's
end-effector ORIENTATION in real time via ur_rtde's servoL() interface.

Prerequisites on the robot side:
  - Robot powered on, brakes released (Program Robot screen or a running program)
  - Remote Control ENABLED and robot toggled to Remote mode on the pendant
  - Static IP reachable from this laptop

Prerequisites on this machine:
  pip install ur_rtde --break-system-packages
  pip install pyserial --break-system-packages
"""

import argparse
import math
import serial
import sys
import threading
import time

import numpy as np

try:
    import rtde_control
    import rtde_receive
except ImportError:
    rtde_control = None
    rtde_receive = None


class DryRunRobot:
    """Drop-in stand-in for rtde_control/rtde_receive that simulates the robot's
    orientation converging toward commanded servoL() targets.
    """

    def __init__(self):
        self.pose = [0.4, 0.0, 0.3, 0.0, 3.1416, 0.0]

    def getActualTCPPose(self):
        return list(self.pose)

    def servoL(self, target_pose, *_args):
        self.pose = list(target_pose)
        return True

    def servoStop(self):
        pass

    def stopScript(self):
        pass


# =====================================================================
# CONFIG
# =====================================================================
ROBOT_IP = "192.168.1.10"
SERIAL_PORT = "/dev/imu_esp32"
BAUD_RATE = 115200

CONTROL_HZ = 500.0
SERVO_LOOKAHEAD_TIME = 0.03
SERVO_GAIN = 800

ANGULAR_GAIN = 6.0
MAX_ANGULAR_SPEED_RAD_S = 1.0
DEADBAND_RAD = 0.005


# =====================================================================
# QUATERNION MATH
# =====================================================================
def quaternion_multiply(q1, q2):
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    w = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2
    x = w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2
    y = w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2
    z = w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2
    return [w, x, y, z]


def quaternion_normalize(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-9:
        return [1.0, 0.0, 0.0, 0.0]
    return [w / n, x / n, y / n, z / n]


def quaternion_conjugate(q):
    w, x, y, z = q
    return [w, -x, -y, -z]


def quaternion_to_rotvec(q):
    """Convert [w,x,y,z] quaternion to UR's axis-angle rotation vector [rx,ry,rz]."""
    w, x, y, z = quaternion_normalize(q)
    if w < 0.0:
        w, x, y, z = -w, -x, -y, -z
    w = max(-1.0, min(1.0, w))
    angle = 2.0 * math.acos(w)
    s = math.sqrt(max(0.0, 1.0 - w * w))
    if s < 1e-6:
        return [0.0, 0.0, 0.0]
    return [x / s * angle, y / s * angle, z / s * angle]


def rotvec_to_quaternion(rv):
    """Convert UR's axis-angle rotation vector [rx,ry,rz] to [w,x,y,z] quaternion."""
    rx, ry, rz = rv
    angle = math.sqrt(rx * rx + ry * ry + rz * rz)
    if angle < 1e-9:
        return [1.0, 0.0, 0.0, 0.0]
    ax, ay, az = rx / angle, ry / angle, rz / angle
    half = angle / 2.0
    s = math.sin(half)
    return [math.cos(half), ax * s, ay * s, az * s]


def quat_error_to_angular_velocity(q_current, q_target, gain, max_speed):
    q_current = quaternion_normalize(q_current)
    q_target = quaternion_normalize(q_target)
    q_err = quaternion_multiply(q_target, quaternion_conjugate(q_current))
    w, x, y, z = quaternion_normalize(q_err)
    if w < 0.0:
        w, x, y, z = -w, -x, -y, -z
    w = max(-1.0, min(1.0, w))
    angle = 2.0 * math.acos(w)
    s = math.sqrt(max(0.0, 1.0 - w * w))
    if s < 1e-6 or angle < 1e-4:
        return [0.0, 0.0, 0.0]
    axis = [x / s, y / s, z / s]
    speed = min(angle * gain, max_speed)
    return [axis[0] * speed, axis[1] * speed, axis[2] * speed]


# =====================================================================
# MOUNT CORRECTION
# =====================================================================
q_90_roll = [0.7071, 0.7071, 0.0, 0.0]
q_180_roll_flip = [0.0, 1.0, 0.0, 0.0]
q_vertical_to_horizontal = [1.0, 0.0, 0.0, 0.0]
q_downward_fix = [0.7071, 0.0, 0.7071, 0.0]
q_180_flip = [0.0, 1.0, 0.0, 0.0]

# Quaternion for 90-degree X-axis rotation
q_x_90 = [0.7071068, 0.7071068, 0.0, 0.0]

# Quaternion for 180-degree Y-axis rotation
q_y_180 = [0.0, 0.0, 1.0, 0.0]

# Quaternion for 180-degree Z-axis rotation
q_z_180 = [0.0, 0.0, 0.0, 1.0]


def compute_robot_quat(raw_q):
    mapped = quaternion_multiply(raw_q, q_vertical_to_horizontal)
    mapped[1] = -mapped[1]

    robot_mapped = list(mapped)
    robot_mapped[1] = -robot_mapped[1]

    base_robot_quat = quaternion_multiply(robot_mapped, q_downward_fix)
    robot_quat = quaternion_multiply(q_180_flip, base_robot_quat)

    # 90 degrees rotation about X axis
    robot_quat_rotated = quaternion_multiply(q_x_90, robot_quat)

    # Swap Y and Z axes
    w, x, y, z = robot_quat_rotated
    robot_quat_swapped = [w, x, z, y]

    # Apply 180 degrees rotation about Z axis
    robot_quat_z_flipped = quaternion_multiply(robot_quat_swapped, q_z_180)

    # Apply 180 degrees rotation about Y axis
    robot_quat_final = quaternion_multiply(robot_quat_z_flipped, q_y_180)

    return robot_quat_final


# =====================================================================
# SERIAL READER THREAD
# =====================================================================
imu_quaternion = [1.0, 0.0, 0.0, 0.0]
imu_lock = threading.Lock()
stop_flag = threading.Event()


def serial_reader():
    global imu_quaternion
    ser = None
    while not stop_flag.is_set():
        if ser is None:
            try:
                ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
                ser.reset_input_buffer()
                print(f"[serial] Connected to {SERIAL_PORT}")
            except Exception as e:
                print(f"[serial] Open failed: {e} (retrying in 1s)")
                time.sleep(1.0)
                continue
        try:
            if ser.in_waiting > 0:
                line = ser.readline().decode("utf-8", errors="ignore").strip()
                parts = line.split(",")
                if len(parts) == 4:
                    w, x, y, z = map(float, parts)
                    with imu_lock:
                        imu_quaternion = [w, x, y, z]
        except Exception as e:
            print(f"[serial] Read error: {e} - reconnecting")
            try:
                ser.close()
            except Exception:
                pass
            ser = None


# =====================================================================
# MAIN CONTROL LOOP
# =====================================================================
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help=(
            "Simulate the control loop locally, no robot/RTDE connection"
            " needed"
        ),
    )
    args = parser.parse_args()

    if args.dry_run:
        print(
            "=== DRY RUN MODE - no robot connection, simulating locally ===\n"
        )
        rtde_c = DryRunRobot()
        rtde_r = rtde_c
    else:
        if rtde_control is None:
            print("ERROR: ur_rtde is not installed. Install with:")
            print("  pip install ur_rtde --break-system-packages")
            print("Or run with --dry-run to test the math without it.")
            sys.exit(1)
        print(f"Connecting to robot at {ROBOT_IP} via RTDE...")
        rtde_c = rtde_control.RTDEControlInterface(ROBOT_IP)
        rtde_r = rtde_receive.RTDEReceiveInterface(ROBOT_IP)
        print("RTDE connected.")
        try:
            safety_mode = rtde_r.getSafetyMode()
            safety_names = {
                1: "NORMAL",
                2: "REDUCED",
                3: "PROTECTIVE_STOP",
                4: "RECOVERY",
                5: "SAFEGUARD_STOP",
                6: "SYSTEM_EMERGENCY_STOP",
                7: "ROBOT_EMERGENCY_STOP",
                8: "VIOLATION",
                9: "FAULT",
            }
            print(
                f"Robot safety mode: {safety_mode} "
                f"({safety_names.get(safety_mode, 'UNKNOWN')})"
            )
            robot_status = rtde_r.getRobotStatus()
            print(f"Robot status bits: {robot_status}")
        except Exception as e:
            print(f"(Could not read safety/status info: {e})")

    reader_thread = threading.Thread(target=serial_reader, daemon=True)
    reader_thread.start()

    start_pose = rtde_r.getActualTCPPose()
    fixed_position = start_pose[0:3]
    print(f"Holding position fixed at: {fixed_position}")
    print("Starting orientation-tracking loop. Ctrl+C to stop.\n")

    dt = 1.0 / CONTROL_HZ
    loop_count = 0

    commanded_quat = rotvec_to_quaternion(start_pose[3:6])

    try:
        while True:
            t_start = time.time()

            with imu_lock:
                raw_q = list(imu_quaternion)

            target_quat = compute_robot_quat(raw_q)

            angular_vel = quat_error_to_angular_velocity(
                commanded_quat,
                target_quat,
                ANGULAR_GAIN,
                MAX_ANGULAR_SPEED_RAD_S,
            )
            mag = math.sqrt(sum(v * v for v in angular_vel))
            if mag < DEADBAND_RAD:
                angular_vel = [0.0, 0.0, 0.0]

            step_quat_delta = [
                1.0,
                angular_vel[0] * dt / 2.0,
                angular_vel[1] * dt / 2.0,
                angular_vel[2] * dt / 2.0,
            ]
            commanded_quat = quaternion_normalize(
                quaternion_multiply(step_quat_delta, commanded_quat)
            )
            new_rotvec = quaternion_to_rotvec(commanded_quat)

            target_pose = fixed_position + new_rotvec

            servo_ok = rtde_c.servoL(
                target_pose,
                0.0,
                0.0,
                dt,
                SERVO_LOOKAHEAD_TIME,
                SERVO_GAIN,
            )
            if not servo_ok and not args.dry_run:
                print("WARNING: servoL() returned False")

            loop_count += 1
            if loop_count % int(CONTROL_HZ) == 0:
                actual_pose = rtde_r.getActualTCPPose()
                actual_quat = rotvec_to_quaternion(actual_pose[3:6])
                actual_speed = rtde_r.getActualTCPSpeed()
                actual_angular_mag = math.sqrt(
                    sum(v * v for v in actual_speed[3:6])
                )
                requested_mag = math.sqrt(sum(v * v for v in angular_vel))
                print(
                    f"target_quat(wxyz)={[round(v,3) for v in target_quat]}  "
                    "commanded_quat(wxyz)="
                    f"{[round(v,3) for v in commanded_quat]}  "
                    f"actual_quat(wxyz)={[round(v,3) for v in actual_quat]}"
                )
                print(
                    "    requested_angular_speed="
                    f"{requested_mag:.3f} rad/s   "
                    f"actual_angular_speed={actual_angular_mag:.3f} rad/s"
                )

            elapsed = time.time() - t_start
            sleep_time = dt - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        stop_flag.set()
        try:
            rtde_c.servoStop()
            rtde_c.stopScript()
        except Exception:
            pass
        print("Robot control stopped cleanly.")


if __name__ == "__main__":
    main()
