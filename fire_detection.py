#!/usr/bin/env pybricks-micropython

from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor
from pybricks.parameters import Port, Color
from pybricks.tools import wait
import drive

brick = EV3Brick()

color_sensor = ColorSensor(Port.S4)
fan_motor = Motor(Port.D)

FAN_POWER = 500
FAN_DURATION = 5000
FLAME_THRESHOLD = 20


# ==========================================
# FIRE DETECTION
# ==========================================

def detect_fire():
    """Return True if the color sensor detects red."""

    detect_light = color_sensor.ambient()

    return detect_light >= FLAME_THRESHOLD


# ==========================================
# FIRE ALARM
# ==========================================

def alarm():
    """Play an audible alarm when fire is detected."""

    print("FIRE DETECTED!")




# ==========================================
# FIRE EXTINGUISHING
# ==========================================

def extinguish(left, right):
    """Activate the fan at maximum power."""

    try:
        brick.speaker.beep()
        fan_motor.dc(FAN_POWER)
        print("Fan ON")

        wait(FAN_DURATION)

    finally:
        fan_motor.stop()
        print("Fan OFF")


# ==========================================
# STOP FAN
# ==========================================

def stop_fan():
    """Stop the fan motor."""

    fan_motor.stop()