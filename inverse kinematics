"""
inverse_kinematics.py - Converts a pen position (x, y) into shoulder and elbow servo angles.

SED1115 Group Project - Brachiograph "Etch-a-Sketch" plotter
Author: <name>        Tester: <name>

Geometry from the project definition diagram (all in mm):
    shoulder pivot A = (-50, 139.5), upper arm La = 155, forearm Lb = 155

Angles (match the diagram, where C = (139.4, 73) gives alpha = 120.3, beta = 99.3):
    alpha - upper arm angle, measured counter-clockwise from straight DOWN
    beta  - elbow bend = 180 - (interior angle between the two arm links)

Servo angle = arm angle + OFFSET. The offsets depend on how the servo horns are
mounted on YOUR jig - adjust SHOULDER_OFFSET / ELBOW_OFFSET while calibrating.
"""

import math

UPPER_ARM_LEN = 155.0
FOREARM_LEN = 155.0

SHOULDER_OFFSET = -60.0   # CHECK on the jig
ELBOW_OFFSET = 0.0        # CHECK on the jig


def arm_angles(Ax, Ay, Cx, Cy, La=UPPER_ARM_LEN, Lb=FOREARM_LEN):
    """
    Law-of-cosines solution, elbow-up (as in the diagram).
    Inputs : shoulder (Ax, Ay), pen target (Cx, Cy), link lengths
    Returns: (alpha, beta) in degrees
    Raises : ValueError if the target is out of reach
    """
    dx = Cx - Ax
    dy = Cy - Ay
    d = math.sqrt(dx * dx + dy * dy)
    if d == 0 or d > La + Lb or d < abs(La - Lb):
        raise ValueError("point ({:.1f}, {:.1f}) is out of reach".format(Cx, Cy))

    angle_to_target = math.atan2(dy, dx)
    gamma = math.acos(max(-1.0, min(1.0, (La * La + d * d - Lb * Lb) / (2 * La * d))))
    interior = math.acos(max(-1.0, min(1.0, (La * La + Lb * Lb - d * d) / (2 * La * Lb))))

    alpha = math.degrees(angle_to_target + gamma) + 90.0
    beta = 180.0 - math.degrees(interior)
    return alpha, beta


def forward_kinematics(Ax, Ay, alpha, beta, La=UPPER_ARM_LEN, Lb=FOREARM_LEN):
    """
    Opposite direction, used to test arm_angles().
    Inputs : shoulder (Ax, Ay), alpha, beta in degrees
    Returns: pen position (x, y)
    """
    upper = math.radians(alpha - 90.0)
    bx = Ax + La * math.cos(upper)
    by = Ay + La * math.sin(upper)
    fore = upper - math.radians(beta)
    return bx + Lb * math.cos(fore), by + Lb * math.sin(fore)


def inverse_kinematics(Ax, Ay, Cx, Cy):
    """
    Called by robot_arm.py and plotter_main.py.
    Returns: (shoulder_servo_angle, elbow_servo_angle) in degrees
    Raises : ValueError if the point is unreachable or needs a servo angle outside 0..180
    """
    alpha, beta = arm_angles(Ax, Ay, Cx, Cy)
    shoulder = alpha + SHOULDER_OFFSET
    elbow = beta + ELBOW_OFFSET
    if not (0 <= shoulder <= 180 and 0 <= elbow <= 180):
        raise ValueError("point ({:.1f}, {:.1f}) needs servo angles outside 0-180".format(Cx, Cy))
    return shoulder, elbow
