"""Closed-form kinematics of the 4R arm, in the base_footprint frame.

Every link points straight up at zero; a positive pitch leans it forward. `pitch` is the
tool angle from vertical-up, so pi points the gripper straight down.
"""
import math

SHOULDER_Z = 0.45   # shoulder axis above the floor
UPPER = 0.30
FOREARM = 0.28
TCP = 0.15          # wrist axis to grasp point
JOINTS = ['arm_yaw_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint']
LIMITS = [(-2.9, 2.9), (-1.6, 1.9), (-2.5, 2.5), (-2.2, 2.2)]


def forward(q):
    """Joint angles -> (x, y, z, pitch) of the tcp."""
    yaw, a, ab, pitch = q[0], q[1], q[1] + q[2], q[1] + q[2] + q[3]
    r = UPPER * math.sin(a) + FOREARM * math.sin(ab) + TCP * math.sin(pitch)
    z = SHOULDER_Z + UPPER * math.cos(a) + FOREARM * math.cos(ab) + TCP * math.cos(pitch)
    return r * math.cos(yaw), r * math.sin(yaw), z, pitch


def inverse(x, y, z, pitch=math.pi):
    """Elbow-up joint angles reaching (x, y, z) at the given pitch, or None."""
    wrist_r = math.hypot(x, y) - TCP * math.sin(pitch)
    wrist_z = z - SHOULDER_Z - TCP * math.cos(pitch)
    d2 = wrist_r ** 2 + wrist_z ** 2
    c = (d2 - UPPER ** 2 - FOREARM ** 2) / (2 * UPPER * FOREARM)
    if abs(c) > 1.0:
        return None
    elbow = math.acos(c)
    shoulder = math.atan2(wrist_r, wrist_z) - math.atan2(
        FOREARM * math.sin(elbow), UPPER + FOREARM * math.cos(elbow))
    q = [math.atan2(y, x), shoulder, elbow, pitch - shoulder - elbow]
    return q if all(lo <= v <= hi for v, (lo, hi) in zip(q, LIMITS)) else None
