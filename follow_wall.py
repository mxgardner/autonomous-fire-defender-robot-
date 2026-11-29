#!/usr/bin/env pybricks-micropython

# Paul's section

from pybricks.hubs import EV3Brick
from pybricks.ev3devices import UltrasonicSensor, TouchSensor
from pybricks.parameters import Port
from pybricks.tools import wait

import drive

brick = EV3Brick()

# Sensors
ultrasonic = UltrasonicSensor(Port.S2)
touch_sensor = TouchSensor(Port.S1)

# Wall configuration (mm)
WALL_DETECTION_DISTANCE = 200
TARGET_WALL_DISTANCE = 150
WALL_TOLERANCE = 30
MAX_WALL_DISTANCE = 350

STEP_DISTANCE = 50
BACKOFF_DISTANCE = 50

# Turning configuration (degrees)
TURN_ANGLE = 40
CORRECTION_ANGLE = 15
SCAN_ANGLE = 45

# Wall checking configuration
SCAN_INTERVAL = 3
MAX_CLEAR_STEPS = 2

# Wall tracking state
following_wall = False
clear_steps = 0
forward_steps = 0


# ==========================================
# WALL DETECTION
# ==========================================

def detect_wall():
    """Detect a wall or continue tracking an existing wall."""

    return (
        following_wall
        or touch_sensor.pressed()
        or ultrasonic.distance() <= WALL_DETECTION_DISTANCE
    )


# ==========================================
# CHECK LEFT WALL
# ==========================================

def check_left_wall(left, right):
    """Look left, measure distance, and restore heading."""

    brick.screen.print("Checking left wall")

    original_heading = drive.gyro.angle()

    # Turn toward the left wall
    drive.turn(left, right, SCAN_ANGLE)

    wait(100)

    distance = ultrasonic.distance()

    # Restore the original heading
    restore_angle = drive.gyro.angle() - original_heading

    drive.turn(left, right, restore_angle)

    brick.screen.print("Left scan:", distance)

    return distance


# ==========================================
# WALL FOLLOWING
# ==========================================

def follow_wall(left, right):
    """Perform one step of left-wall following."""

    global following_wall
    global clear_steps
    global forward_steps

    following_wall = True

    distance = ultrasonic.distance()

    brick.screen.clear()
    brick.screen.print("Following left wall")
    brick.screen.print("Front:", distance)
    brick.screen.print("Touch:", touch_sensor.pressed())

    # --------------------------------------
    # Left-side physical contact
    # --------------------------------------

    if touch_sensor.pressed():

        brick.screen.print("Left contact")
        brick.screen.print("Turning right")

        # Move away from the left wall
        drive.turn(left, right, -TURN_ANGLE)

        clear_steps = 0
        forward_steps = 0

        return

    # --------------------------------------
    # Wall directly ahead
    # --------------------------------------

    if distance <= WALL_DETECTION_DISTANCE:

        brick.screen.print("Wall ahead")

        # Back away if extremely close
        if distance < 100:
            drive.straight(left, right, -BACKOFF_DISTANCE)

        # Turn right to keep the wall on the left
        drive.turn(left, right, -90)

        clear_steps = 0
        forward_steps = 0

        return

    # --------------------------------------
    # Periodically check the left wall
    # --------------------------------------

    if forward_steps >= SCAN_INTERVAL:

        forward_steps = 0

        left_distance = check_left_wall(left, right)

        # Wall potentially lost
        if left_distance > MAX_WALL_DISTANCE:

            clear_steps += 1

            brick.screen.print("Wall missing")
            brick.screen.print("Checks:", clear_steps)

            # Confirm that the wall is gone
            if clear_steps >= MAX_CLEAR_STEPS:

                brick.screen.print("Wall lost")
                brick.screen.print("Returning to wander")

                reset_tracking()

                return

        else:

            clear_steps = 0

            # Approximate perpendicular distance
            # when scanning at 45 degrees
            wall_distance = left_distance * 0.7071

            if wall_distance < TARGET_WALL_DISTANCE - WALL_TOLERANCE:

                brick.screen.print("Too close")

                # Steer away from left wall
                drive.turn(left, right, -CORRECTION_ANGLE)

            elif wall_distance > TARGET_WALL_DISTANCE + WALL_TOLERANCE:

                brick.screen.print("Too far")

                # Steer toward left wall
                drive.turn(left, right, CORRECTION_ANGLE)

    # --------------------------------------
    # Continue moving along the wall
    # --------------------------------------

    if (
        not touch_sensor.pressed()
        and ultrasonic.distance() > WALL_DETECTION_DISTANCE
    ):

        brick.screen.print("Moving forward")

        drive.straight(left, right, STEP_DISTANCE)

        forward_steps += 1


# ==========================================
# RESET WALL TRACKING
# ==========================================

def reset_tracking():
    """Clear wall tracking and return to wandering."""

    global following_wall
    global clear_steps
    global forward_steps

    following_wall = False
    clear_steps = 0
    forward_steps = 0