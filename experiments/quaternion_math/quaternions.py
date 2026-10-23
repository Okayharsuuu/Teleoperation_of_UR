"""quaternions.py

The small quaternion toolkit used throughout the project, gathered in one
place with plain explanations. Convention everywhere: [w, x, y, z],
scalar first, which is what the BNO085 sends and what Genesis expects.

UR robots describe orientation as a rotation vector [rx, ry, rz] instead
(axis * angle, in radians), so conversions both ways are included.
"""

import math


def multiply(q1, q2):
    """Hamilton product q1 * q2.

    Read it right to left as "apply q2, then q1" when rotating vectors
    in a fixed frame. Order matters: multiply(a, b) != multiply(b, a).
    """
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return [
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ]


def conjugate(q):
    """Inverse rotation, for a unit quaternion."""
    w, x, y, z = q
    return [w, -x, -y, -z]


def norm(q):
    return math.sqrt(sum(v * v for v in q))


def normalize(q):
    n = norm(q)
    if n < 1e-9:
        return [1.0, 0.0, 0.0, 0.0]
    return [v / n for v in q]


def from_axis_angle(axis, angle_rad):
    """Quaternion for a rotation of angle_rad about axis (any length)."""
    ax, ay, az = axis
    n = math.sqrt(ax * ax + ay * ay + az * az)
    ax, ay, az = ax / n, ay / n, az / n
    s = math.sin(angle_rad / 2)
    return [math.cos(angle_rad / 2), ax * s, ay * s, az * s]


def to_axis_angle(q):
    """Return (axis, angle_rad) with angle in [0, pi]."""
    w, x, y, z = normalize(q)
    if w < 0:  # q and -q are the same rotation; pick the short way round
        w, x, y, z = -w, -x, -y, -z
    angle = 2 * math.acos(max(-1.0, min(1.0, w)))
    s = math.sqrt(max(0.0, 1 - w * w))
    if s < 1e-9:
        return [1.0, 0.0, 0.0], 0.0
    return [x / s, y / s, z / s], angle


def rotate_vector(q, v):
    """Rotate 3-vector v by quaternion q (q * v * q_conj)."""
    p = [0.0, *v]
    r = multiply(multiply(q, p), conjugate(q))
    return r[1:]


def to_rotvec(q):
    """[w,x,y,z] -> UR rotation vector [rx, ry, rz]."""
    axis, angle = to_axis_angle(q)
    return [a * angle for a in axis]


def from_rotvec(rv):
    """UR rotation vector [rx, ry, rz] -> [w,x,y,z]."""
    angle = math.sqrt(sum(v * v for v in rv))
    if angle < 1e-12:
        return [1.0, 0.0, 0.0, 0.0]
    return from_axis_angle(rv, angle)


def to_euler_zyx_deg(q):
    """(yaw, pitch, roll) in degrees. For printing only, never for control:
    Euler angles hit gimbal lock at pitch = +/-90 deg."""
    w, x, y, z = normalize(q)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    return math.degrees(yaw), math.degrees(pitch), math.degrees(roll)


def angle_between(q1, q2):
    """Smallest rotation angle (rad) taking q1 to q2."""
    d = abs(sum(a * b for a, b in zip(normalize(q1), normalize(q2))))
    return 2 * math.acos(min(1.0, d))


def same_rotation(q1, q2, tol=1e-3):
    return angle_between(q1, q2) < tol
