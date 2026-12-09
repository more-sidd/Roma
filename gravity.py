"""Gravity model for the SO-101 (pure Python, reuses the URDF chain from kinematics.py).

The STS3215 is a position servo with no torque mode, so "gravity compensation" here means
feed-forward: for each loaded joint, work out the torque gravity puts on it at the current
pose and shift the goal the other way by tau * gain, so the P-term's steady-state sag is
cancelled. The model gives the *shape* (how the torque changes with pose); the per-joint
`gain` (motor steps of sag per N·m) is measured on the real arm with the Sample / Fit buttons.

Masses and centres of mass are rough numbers for an SO-101 with motors (the URDF's own values
aren't copied here). Each is (parent joint index, joint-frame a, joint-frame b, fraction, kg):
the point sits `fraction` of the way from the origin of frame a to frame b ("tool" = tool point).
A mass loads joint j when its parent joint index >= j. Joint order = kinematics.JOINT_ORDER.
"""
import math

import kinematics as kin

G = 9.81
# index: 0 pan, 1 lift, 2 elbow, 3 wrist_flex, 4 wrist_roll
MASSES = (
    (1, 1, 2, 0.5, 0.12),        # upper arm
    (1, 2, 2, 0.0, 0.06),        # elbow motor
    (2, 2, 3, 0.5, 0.10),        # lower arm
    (2, 3, 3, 0.0, 0.06),        # wrist-flex motor
    (3, 3, "tool", 0.5, 0.09),   # wrist roll + gripper body
    (4, "tool", "tool", 0.0, 0.03),  # moving jaw + gripper motor
)
LOADED = (1, 2, 3)  # chain indices: shoulder_lift, elbow_flex, wrist_flex (motor IDs 5, 4, 3)
DEFAULT_GAIN = {5: 40.0, 4: 40.0, 3: 40.0}  # steps of sag per N·m; a guess until fitted


def _frames(q):
    """Origins and z axes (world) of each joint frame, plus the tool point."""
    t = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    pts, axes = [], []
    for o, qi in zip(kin._ORIGINS, q):
        t = kin._mul(kin._mul(t, o), kin._rotz(qi))
        pts.append((t[0][3], t[1][3], t[2][3]))
        axes.append((t[0][2], t[1][2], t[2][2]))
    t = kin._mul(t, kin._TOOL_T)
    tool = (t[0][3], t[1][3], t[2][3])
    return pts, axes, tool


def torques(q):
    """Gravity torque (N·m) about each joint axis in the joint's positive (URDF) direction.
    q: 5 angles in rad (JOINT_ORDER). Returns a list of 5; pan and roll are ~0 by geometry."""
    pts, axes, tool = _frames(q)

    def point(k):
        return tool if k == "tool" else pts[k]

    masses = []
    for parent, a, b, frac, kg in MASSES:
        pa, pb = point(a), point(b)
        masses.append((parent, [pa[i] + frac * (pb[i] - pa[i]) for i in range(3)], kg * G))
    out = []
    for j in range(5):
        pj, aj = pts[j], axes[j]
        tau = 0.0
        for parent, c, w in masses:
            if parent >= j:
                rx, ry = c[0] - pj[0], c[1] - pj[1]
                tau += w * (-aj[0] * ry + aj[1] * rx)  # a . (r x (0,0,-w))
        out.append(tau)
    return out


def fit_gain(samples):
    """Least-squares k in sag = k * tau through the origin. samples: [(tau, sag_steps)].
    Returns None unless there are >= 3 samples with real torque in them."""
    num = sum(t * s for t, s in samples)
    den = sum(t * t for t, _ in samples)
    if len(samples) < 3 or den < 0.05:
        return None
    return num / den
