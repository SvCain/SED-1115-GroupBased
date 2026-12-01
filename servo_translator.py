def translate(angle: float) -> int:
    angle = max(0, min(angle, 180))

    # Convert the angle into a pulse width (microseconds)
    pulse_width = 500 + (2000 * angle / 180)

    # Convert pulse width into a duty cycle value (0-65535)
    value = int((pulse_width / 20000) * 65535)

    return value