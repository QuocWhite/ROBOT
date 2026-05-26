"""
Robot Arm Kinematics - DH-based forward & inverse kinematics for 3-DOF arm.

DH Parameters (Standard DH convention, from design report):
  Link | a(cm) | α(rad) | d(cm) | θ(rad)
  1    | 0     | π/2    | 12.5  | θ1  (base rotation, L1)
  2    | 14    | 0      | 0     | θ2  (shoulder, L2)
  3    | 14    | 0      | 0     | θ3  (elbow, L3)
  4    | 4.5   | 0      | 0     | -(θ2+θ3)
  5    | 2.5   | 0      | 0     | -π/2

  a2=L2=14, a3=L3=14, a4=4.5, d1=L1=12.5, a5=2.5
  steps_per_deg = 200×4×4/360 = 8.889 (1.8° stepper, 1/4 microstep, 4:1 GT2)
"""

import math

# Link lengths (cm) from design report (L1-L4, d)
A2 = 14.0   # L2 = upper arm
A3 = 14.0   # L3 = forearm
A4 = 4.5    # L4 = tool length
D1 = 12.5   # L1 = base height
A5 = 2.5    # tool Z offset (not in doc, measured from robot)

# Calibration: steps per degree for each joint.
# Calculated: 200 motor steps/rev × 4 microsteps × 4:1 reduction / 360 = 8.889
_STEPS_PER_DEG = [8.889, 8.889, 8.889]
_HOME_OFFSET_DEG = [0.0, 0.0, 0.0]  # angle (deg) at home position (joint_pos=0)
_JOINT_LIMITS_DEG = [
    (-170, 170),   # J1 base rotation
    (-120, 120),   # J2 shoulder
    (-135, 135),   # J3 elbow
]

# Step limits (match Arduino firmware JOINT_MIN/JOINT_MAX)
_STEP_LIMITS = [
    (-10000, 10000),  # J1
    (-500, 2000),     # J2 (tight limits to avoid link collision)
    (-4000, 4000),    # J3
]


def set_calibration(steps_per_deg, home_offset_deg=None, joint_limits_deg=None):
    for i in range(3):
        _STEPS_PER_DEG[i] = steps_per_deg[i]
    if home_offset_deg:
        for i in range(3):
            _HOME_OFFSET_DEG[i] = home_offset_deg[i]
    if joint_limits_deg:
        for i in range(3):
            _JOINT_LIMITS_DEG[i] = joint_limits_deg[i]


def get_calibration():
    return {
        "steps_per_deg": list(_STEPS_PER_DEG),
        "home_offset_deg": list(_HOME_OFFSET_DEG),
        "joint_limits_deg": list(_JOINT_LIMITS_DEG),
    }


def steps_to_angles(steps):
    angles_deg = [0.0, 0.0, 0.0]
    for i in range(3):
        angles_deg[i] = steps[i] / _STEPS_PER_DEG[i] + _HOME_OFFSET_DEG[i]
    return angles_deg


def angles_to_steps(angles_deg):
    steps = [0, 0, 0]
    for i in range(3):
        raw = (angles_deg[i] - _HOME_OFFSET_DEG[i]) * _STEPS_PER_DEG[i]
        steps[i] = int(round(raw))
    return steps


def forward_kinematics(joint_pos_steps):
    """
    Compute end-effector position (x, y, z in cm) from joint positions (steps).
    Returns (x, y, z) or None if out of reach.
    """
    angles_deg = steps_to_angles(joint_pos_steps)
    theta1 = math.radians(angles_deg[0])
    theta2 = math.radians(angles_deg[1])
    theta3 = math.radians(angles_deg[2])

    c1 = math.cos(theta1)
    s1 = math.sin(theta1)
    c2 = math.cos(theta2)
    s2 = math.sin(theta2)
    c23 = math.cos(theta2 + theta3)
    s23 = math.sin(theta2 + theta3)

    px = c1 * (A2 * c2 + A3 * c23 + A4)
    py = s1 * (A2 * c2 + A3 * c23 + A4)
    pz = A2 * s2 + A3 * s23 + (D1 - A5)
    return (px, py, pz)


def inverse_kinematics(x, y, z, elbow_up=True):
    """
    Compute joint positions (steps) from end-effector position (x, y, z in cm).
    Returns [j1_steps, j2_steps, j3_steps] or None if unreachable.
    """
    # θ1 = atan2(y, x)
    theta1 = math.atan2(y, x)

    r_proj = math.sqrt(x * x + y * y)
    z_prime = z - (D1 - A5)
    r_prime = r_proj - A4

    d_sq = r_prime * r_prime + z_prime * z_prime
    a2_sq = A2 * A2
    a3_sq = A3 * A3

    cos_theta3 = (d_sq - a2_sq - a3_sq) / (2.0 * A2 * A3)
    if cos_theta3 < -1.0 or cos_theta3 > 1.0:
        return None

    theta3 = math.acos(cos_theta3)
    if not elbow_up:
        theta3 = -theta3

    k1 = A2 + A3 * math.cos(theta3)
    k2 = A3 * math.sin(theta3)
    theta2 = math.atan2(
        z_prime * k1 - r_prime * k2,
        r_prime * k1 + z_prime * k2
    )

    angles_deg = [
        math.degrees(theta1),
        math.degrees(theta2),
        math.degrees(theta3),
    ]

    for i in range(3):
        lo, hi = _JOINT_LIMITS_DEG[i]
        if angles_deg[i] < lo or angles_deg[i] > hi:
            return None

    return angles_to_steps(angles_deg)


def check_step_limits(steps):
    """Check if joint steps are within mechanical limits. Returns list of error messages."""
    errors = []
    for i in range(3):
        lo, hi = _STEP_LIMITS[i]
        if steps[i] < lo or steps[i] > hi:
            errors.append(f"J{i+1}={steps[i]} (limit {lo}~{hi})")
    return errors


def check_reachable(x, y, z):
    """Check if (x, y, z) is reachable without computing full IK."""
    r = math.sqrt(x * x + y * y)
    z_prime = z - (D1 - A5)
    r_prime = r - A4
    d_sq = r_prime * r_prime + z_prime * z_prime
    return d_sq <= (A2 + A3) * (A2 + A3) and d_sq >= (A2 - A3) * (A2 - A3)
