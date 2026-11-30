#!/usr/bin/env pybricks-micropython

# Paul's section

from pybricks.hubs import EV3Brick
from pybricks.ev3devices import UltrasonicSensor
from pybricks.parameters import Port
from pybricks.tools import wait

import drive

brick = EV3Brick()

# Sensors
ultrasonic = UltrasonicSensor(Port.S2)

# Wall configuration (mm)
WALL_DETECTION_DISTANCE = 200
TARGET_WALL_DISTANCE = 150
WALL_TOLERANCE = 30
MAX_WALL_DISTANCE = 350

STEP_DISTANCE = 50
BACKOFF_DISTANCE = 50

# Turning configuration (degrees)
CORRECTION_ANGLE = 15
SCAN_ANGLE = 45

# Wall checking configuration
SCAN_INTERVAL = 3
MAX_CLEAR_STEPS = 2

# Wall following limit
MAX_FOLLOW_STEPS = 5
ESCAPE_ANGLE = 60
ESCAPE_DISTANCE = 100

# Wall tracking state
following_wall = False
clear_steps = 0
forward_steps = 0
follow_steps = 0


# ==========================================
# WALL DETECTION
# ==========================================

def detect_wall():
    """Detect a wall or continue tracking an existing wall."""

    return (
        following_wall
        or ultrasonic.distance() <= WALL_DETECTION_DISTANCE
    )


# ==========================================
# CHECK LEFT WALL
# ==========================================

def check_left_wall(left, right):
    """Look left, measure distance, and return to heading."""

    brick.screen.print("Checking left wall")

    # Turn toward the left wall
    drive.turn(left, right, SCAN_ANGLE)

    wait(100)

    # Measure distance
    distance = ultrasonic.distance()

    # Restore heading without a gyro
    drive.turn(left, right, -SCAN_ANGLE)

    brick.screen.print("Left scan:", distance)

    return distance


# ==========================================
# WALL FOLLOWING
# ==========================================

def follow_wall(left, right):
    """Follow the left wall for a limited number of steps."""

    global following_wall
    global clear_steps
    global forward_steps
    global follow_steps

    following_wall = True
    follow_steps += 1

    distance = ultrasonic.distance()

    brick.screen.clear()
    brick.screen.print("Following left wall")
    brick.screen.print("Front:", distance)
    brick.screen.print("Attempt:", follow_steps)

    # --------------------------------------
    # Maximum wall-following attempts
    # --------------------------------------

    if follow_steps > MAX_FOLLOW_STEPS:

        brick.screen.print("Wall follow limit")
        brick.screen.print("Returning to wander")

        # Turn away from the wall
        drive.turn(left, right, -ESCAPE_ANGLE)

        # Move away if the path is clear
        if ultrasonic.distance() > WALL_DETECTION_DISTANCE:

            drive.straight(left, right, ESCAPE_DISTANCE)

        # Reset wall tracking
        reset_tracking()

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

            # Too close to the wall
            if wall_distance < TARGET_WALL_DISTANCE - WALL_TOLERANCE:

                brick.screen.print("Too close")

                drive.turn(left, right, -CORRECTION_ANGLE)

            # Too far from the wall
            elif wall_distance > TARGET_WALL_DISTANCE + WALL_TOLERANCE:

                brick.screen.print("Too far")

                drive.turn(left, right, CORRECTION_ANGLE)

    # --------------------------------------
    # Continue moving along the wall
    # --------------------------------------

    if ultrasonic.distance() > WALL_DETECTION_DISTANCE:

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
    global follow_steps

    following_wall = False
    clear_steps = 0
    forward_steps = 0
    follow_steps = 0