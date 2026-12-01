"""
servo_main.py - EARLY TEST ONLY: each knob drives one servo directly (no X/Y control).
Replaced by plotter_main.py - do not use as the final program.

SED1115 Group Project - Brachiograph "Etch-a-Sketch" plotter
Author: <name>        Tester: <name>
"""

from machine import ADC, Pin, PWM
import time

from servo_translator import translate


SERVO_FREQUENCY = 50
SHOULDER_PIN = 14
ELBOW_PIN = 15
PEN_PIN = 16
PEN_BUTTON_PIN = 22
X_POTENTIOMETER = 0  # ADC0 is GP26 (A0)
Y_POTENTIOMETER = 1  # ADC1 is GP27 (A1)

PEN_UP_ANGLE = 90
PEN_DOWN_ANGLE = 45
BUTTON_DEBOUNCE_MS = 40
LOOP_DELAY_MS = 20


def create_servo(pin_number: int) -> PWM:
    servo = PWM(Pin(pin_number))
    servo.freq(SERVO_FREQUENCY)
    return servo


def set_servo_angle(servo: PWM, angle: int) -> None:
    servo.duty_u16(translate(angle))


def potentiometer_angle(potentiometer: ADC) -> int:
    return potentiometer.read_u16() * 180 // 65535


shoulder_servo = create_servo(SHOULDER_PIN)
elbow_servo = create_servo(ELBOW_PIN)
pen_servo = create_servo(PEN_PIN)
x_potentiometer = ADC(X_POTENTIOMETER)
y_potentiometer = ADC(Y_POTENTIOMETER)
pen_button = Pin(PEN_BUTTON_PIN, Pin.IN, Pin.PULL_UP)

pen_is_down = False
set_servo_angle(pen_servo, PEN_UP_ANGLE)

last_button_reading = pen_button.value()
stable_button_state = last_button_reading
last_button_change = time.ticks_ms()

try:
    while True:
        set_servo_angle(shoulder_servo, potentiometer_angle(x_potentiometer))
        set_servo_angle(elbow_servo, potentiometer_angle(y_potentiometer))

        button_reading = pen_button.value()
        now = time.ticks_ms()
        if button_reading != last_button_reading:
            last_button_reading = button_reading
            last_button_change = now

        if (time.ticks_diff(now, last_button_change) >= BUTTON_DEBOUNCE_MS
                and button_reading != stable_button_state):
            stable_button_state = button_reading
            if stable_button_state == 0:
                pen_is_down = not pen_is_down
                pen_angle = PEN_DOWN_ANGLE if pen_is_down else PEN_UP_ANGLE
                set_servo_angle(pen_servo, pen_angle)

        time.sleep_ms(LOOP_DELAY_MS)
finally:
    shoulder_servo.deinit()
    elbow_servo.deinit()
    pen_servo.deinit()
