"""
robot_arm.py - Moves the shoulder/elbow servos with calibration error compensation.
Run on its own, it moves the arm to one test point (100, 100).

SED1115 Group Project - Brachiograph "Etch-a-Sketch" plotter
Author: <name>        Tester: <name>
"""

from machine import Pin, PWM
import math
import time

# Import inverse kinematics
from inverse_kinematics import inverse_kinematics

# GPIO pins used by the connected servos (see Lab 6 layout)
SHOULDER_PIN = 14
ELBOW_PIN = 15
SERVO_FREQUENCY = 50

shoulder = PWM(Pin(SHOULDER_PIN))
elbow = PWM(Pin(ELBOW_PIN))

shoulder.freq(SERVO_FREQUENCY)
elbow.freq(SERVO_FREQUENCY)

# Move servo to an angle
def move_servo(servo, angle):

    angle = max(0, min(180, angle))

    pulse = 500 + (angle / 180) * 2000
    duty = int((pulse / 20000) * 65535)

    servo.duty_u16(duty)

# Read calibration file
def calibration_setup(filename):
    calibration_table = {"shoulder": [], "elbow": []}

    with open(filename, "r") as file:
        for line in file:
            line = line.strip()
            if not line or line.startswith("#"):
                continue

            parts = line.split(",")
            if len(parts) != 3:
                continue

            servo, angle_text, error_text = parts
            servo = servo.strip().lower()

            try:
                angle = float(angle_text.strip())
                error = float(error_text.strip())
            except (ValueError, TypeError):
                # Placeholder/template values are not measured calibration data.
                continue

            if servo in calibration_table and 0 <= angle <= 180:
                calibration_table[servo].append((angle, error))

    for data in calibration_table.values():
        data.sort(key=lambda point: point[0])

    return calibration_table

# Interpolate calibration error
def interpolate_error(data, desired_angle):
    if not data:
        return 0.0

    data.sort(key=lambda x: x[0])

    # Find two surrounding measurements
    for i in range(len(data) - 1):

        angle1, error1 = data[i]
        angle2, error2 = data[i + 1]

        if angle1 <= desired_angle <= angle2:

            # Linear interpolation
            error = error1 + (
                (desired_angle - angle1)
                * (error2 - error1)
                / (angle2 - angle1)
            )

            return error

    # Use nearest endpoint outside the measured range
    return min(
        data,
        key=lambda x: abs(x[0] - desired_angle)
    )[1]

# Send compensated servo angle
def send_compensated_angle(
    servo_name,
    desired_angle,
    calibration_table
):

    error = interpolate_error(
        calibration_table[servo_name],
        desired_angle
    )

    # Error = actual angle - desired angle
    # Subtract error to compensate
    corrected_angle = desired_angle - error

    if servo_name == "shoulder":
        move_servo(shoulder, corrected_angle)

    elif servo_name == "elbow":
        move_servo(elbow, corrected_angle)

    else:
        raise ValueError("Invalid servo name")

def main():
    if "__file__" in globals() and "/" in __file__:
        script_dir = __file__.rsplit("/", 1)[0]
        calibration_file = script_dir + "/calibration_data_X.txt"
    elif "__file__" in globals() and "\\" in __file__:
        script_dir = __file__.rsplit("\\", 1)[0]
        calibration_file = script_dir + "\\calibration_data_X.txt"
    else:
        calibration_file = "calibration_data_X.txt"

    calibration = calibration_setup(calibration_file)

    if not calibration["shoulder"] or not calibration["elbow"]:
        print("No measured calibration data found; moving without compensation.")

    try:
        servoA, servoB = inverse_kinematics(
            Ax=-50,
            Ay=139.5,
            Cx=100,
            Cy=100
        )

        send_compensated_angle("shoulder", servoA, calibration)
        send_compensated_angle("elbow", servoB, calibration)

        print("Shoulder angle: {:.1f}".format(servoA))
        print("Elbow angle: {:.1f}".format(servoB))
    except (ValueError, ZeroDivisionError) as exc:
        print("Cannot move arm:", exc)


if __name__ == "__main__":
    try:
        main()
    finally:
        shoulder.deinit()
        elbow.deinit()
