"""
plotter_main.py - Etch-a-Sketch control: X/Y knobs move the pen, button toggles pen.

Joins the existing pieces:
  servo_main.py      -> knob reading, pen servo, debounced button
  robot_arm.py       -> calibration table + send_compensated_angle()
  inverse_kinematics -> (x, y) on paper -> (shoulder, elbow) servo angles

Author: <name>        Tester: <name>
"""

from machine import ADC, Pin, PWM
import time

from servo_translator import translate
from inverse_kinematics import inverse_kinematics
# Importing robot_arm also creates its shoulder/elbow PWM objects on GP14/GP15.
from robot_arm import calibration_setup, send_compensated_angle, shoulder, elbow

# ---- Hardware (same pins as servo_main.py)
PEN_PIN = 16
PEN_BUTTON_PIN = 22
X_POTENTIOMETER = 0   # GP26
Y_POTENTIOMETER = 1   # GP27

# ---- Geometry (mm) from the project diagram
SHOULDER_X = -50
SHOULDER_Y = 139.5
PAPER_WIDTH = 215.9
PAPER_HEIGHT = 279.4
MARGIN = 10           # keep the pen off the paper edges

# ---- Behaviour
PEN_UP_ANGLE = 90
PEN_DOWN_ANGLE = 45
BUTTON_DEBOUNCE_MS = 40
LOOP_DELAY_MS = 20
SMOOTHING = 0.2       # 0..1, lower = smoother but slower to follow the knob
MAX_STEP_MM = 4       # most the pen target may move per loop (stops jerky motion)


def knob_to_mm(raw, length):
    """Map a 0..65535 ADC reading onto 0..length mm (inside the margin)."""
    return MARGIN + (raw / 65535) * (length - 2 * MARGIN)


def smooth(old, new):
    """Exponential moving average so the pen doesn't jitter."""
    return new if old is None else old + SMOOTHING * (new - old)


def limit_step(current, target, max_step):
    """Move current toward target by at most max_step."""
    if target > current + max_step:
        return current + max_step
    if target < current - max_step:
        return current - max_step
    return target


def move_pen_to(x, y, calibration):
    """Run inverse kinematics for (x, y) and send calibrated angles to both servos."""
    try:
        shoulder_angle, elbow_angle = inverse_kinematics(
            Ax=SHOULDER_X, Ay=SHOULDER_Y, Cx=x, Cy=y)
    except (ValueError, ZeroDivisionError):
        return  # point out of reach: stay where we are
    send_compensated_angle("shoulder", shoulder_angle, calibration)
    send_compensated_angle("elbow", elbow_angle, calibration)


def main():
    calibration = calibration_setup("calibration_data_X.txt")

    pen_servo = PWM(Pin(PEN_PIN))
    pen_servo.freq(50)
    pen_servo.duty_u16(translate(PEN_UP_ANGLE))
    pen_is_down = False

    x_pot = ADC(X_POTENTIOMETER)
    y_pot = ADC(Y_POTENTIOMETER)
    button = Pin(PEN_BUTTON_PIN, Pin.IN, Pin.PULL_UP)

    last_reading = button.value()
    stable_state = last_reading
    last_change = time.ticks_ms()
    x = y = None           # smoothed knob target
    pen_x = pen_y = None   # where the arm is actually being sent

    try:
        while True:
            # 1. Knobs -> target point on the paper
            x = smooth(x, knob_to_mm(x_pot.read_u16(), PAPER_WIDTH))
            y = smooth(y, knob_to_mm(y_pot.read_u16(), PAPER_HEIGHT))

            # 2. Point -> arm, moving at most MAX_STEP_MM per loop
            if pen_x is None:
                pen_x, pen_y = x, y
            pen_x = limit_step(pen_x, x, MAX_STEP_MM)
            pen_y = limit_step(pen_y, y, MAX_STEP_MM)
            move_pen_to(pen_x, pen_y, calibration)

            # 3. Debounced button toggles the pen (same logic as servo_main.py)
            reading = button.value()
            now = time.ticks_ms()
            if reading != last_reading:
                last_reading = reading
                last_change = now
            if (time.ticks_diff(now, last_change) >= BUTTON_DEBOUNCE_MS
                    and reading != stable_state):
                stable_state = reading
                if stable_state == 0:
                    pen_is_down = not pen_is_down
                    pen_servo.duty_u16(translate(
                        PEN_DOWN_ANGLE if pen_is_down else PEN_UP_ANGLE))

            time.sleep_ms(LOOP_DELAY_MS)
    finally:
        pen_servo.duty_u16(translate(PEN_UP_ANGLE))  # lift pen before letting go
        time.sleep_ms(300)
        pen_servo.deinit()
        shoulder.deinit()
        elbow.deinit()


if __name__ == "__main__":
    main()
