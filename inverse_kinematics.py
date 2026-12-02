"""
inverse_kinematics.py - Converts X/Y positions into servo angles.

SED1115 Group Project - Brachiograph Etch-a-Sketch plotter

Initial implementation: Ariv Batish (GitHub commit)
Mathematical corrections: Elliot Frith
Tester: Elliot Frith (9/9 software unit tests passed)

Geometry from Lab 8 (in mm):
    Shoulder pivot A = (-50, 139.5)
    Upper arm length = 155
    Forearm length = 155

Alpha: shoulder angle measured from straight down.
Beta: elbow bend angle.

Nominal servo equations from Lab 8:
    Shoulder = alpha - 75 degrees
    Elbow = 150 degrees - beta

Servo offsets may require adjustment after physical calibration.
"""

import math

# Lengths of both arm segments in millimetres
UPPER_ARM_LEN = 155.0
FOREARM_LEN = 155.0

# Servo corrections based on the equations from Lab 8
SHOULDER_OFFSET = -75.0   # CHECK on the jig
ELBOW_OFFSET = 150.0        # CHECK on the jig


def arm_angles(Ax, Ay, Cx, Cy, La=UPPER_ARM_LEN, Lb=FOREARM_LEN):
    """
    Law-of-cosines solution, elbow-up (as in the diagram).
    Inputs : shoulder (Ax, Ay), pen target (Cx, Cy), link lengths
    Returns: (alpha, beta) in degrees
    Raises : ValueError if the target is out of reach
    """
    # Make sure all inputs are valid finite numbers
    if not all(math.isfinite(v) for v in (Ax, Ay, Cx, Cy, La, Lb)):
        raise ValueError("Inputs must be finite numbers")

    # Arm segments cannot have zero or negative lengths
    if La <= 0 or Lb <= 0:
        raise ValueError("Arm lengths must be positive")

    # Calculate the horizontal and vertical distances
    # between the shoulder and the desired pen position
    dx = Cx - Ax
    dy = Cy - Ay

    # Calculate the straight-line distance to the target
    d = math.sqrt(dx * dx + dy * dy)

    # Reject positions that the arm cannot physically reach
    # A distance of zero would also cause division by zero
    if d == 0 or d > La + Lb or d < abs(La - Lb):
        raise ValueError("point ({:.1f}, {:.1f}) is out of reach".format(Cx, Cy))

    # Find the direction of the target relative to the shoulder
    angle_to_target = math.atan2(dy, dx)

    # Use the law of cosines to calculate the triangle angles
    # Limit the inputs to acos to avoid rounding errors
    gamma = math.acos(max(-1.0, min(1.0, (La * La + d * d - Lb * Lb) / (2 * La * d))))
    interior = math.acos(max(-1.0, min(1.0, (La * La + Lb * Lb - d * d) / (2 * La * Lb))))

    # Convert from radians to degrees and use the
    # angle reference system shown in Lab 8
    alpha = math.degrees(angle_to_target + gamma) + 90.0
    beta = 180.0 - math.degrees(interior)
    return alpha, beta


def forward_kinematics(Ax, Ay, alpha, beta, La=UPPER_ARM_LEN, Lb=FOREARM_LEN):
    """
    Opposite direction, used to test arm_angles().
    Inputs : shoulder (Ax, Ay), alpha, beta in degrees
    Returns: pen position (x, y)
    """

    # Convert the shoulder angle back into radians
    # for the trigonometric calculations
    upper = math.radians(alpha - 90.0)

    # Calculate the position of the elbow joint
    bx = Ax + La * math.cos(upper)
    by = Ay + La * math.sin(upper)

    # Calculate the direction of the forearm
    fore = upper - math.radians(beta)

    # Calculate and return the resulting pen coordinates
    return bx + Lb * math.cos(fore), by + Lb * math.sin(fore)


def inverse_kinematics(Ax, Ay, Cx, Cy):
    """
    Called by robot_arm.py and plotter_main.py.
    Returns: (shoulder_servo_angle, elbow_servo_angle) in degrees
    Raises : ValueError if the point is unreachable or needs a servo angle outside 0..180
    """

    # First calculate the geometric joint angles
    alpha, beta = arm_angles(Ax, Ay, Cx, Cy)

    # Convert the geometric angles into servo commands
    # using the equations provided in Lab 8
    shoulder = alpha + SHOULDER_OFFSET
    elbow = ELBOW_OFFSET - beta

     # Reject the requested position if either calculated
    # servo command is outside the permitted numerical range
    if not (0 <= shoulder <= 180 and 0 <= elbow <= 180):
        raise ValueError("point ({:.1f}, {:.1f}) needs servo angles outside 0-180".format(Cx, Cy))
    return shoulder, elbow
