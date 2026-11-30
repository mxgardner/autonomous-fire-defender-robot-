#!/usr/bin/env pybricks-micropython

# Paul's section

from random import randint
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
wall_side = None   # "left" or "right"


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
# CHOOSE WALL SIDE
# ==========================================

def choose_wall_side():
    """Randomly choose which side wall to follow."""

    global wall_side

    if randint(0, 1) == 0:
        wall_side = "left"
    else:
        wall_side = "right"

    brick.screen.print("Side:", wall_side)


# ==========================================
# CHECK SIDE WALL
# ==========================================

def check_side_wall(left, right):
    """Look toward the chosen wall side, measure distance, and restore heading."""

    if wall_side == "left":
        brick.screen.print("Checking left wall")
        drive.turn(left, right, SCAN_ANGLE)

        wait(100)

        distance = ultrasonic.distance()

        drive.turn(left, right, -SCAN_ANGLE)

        brick.screen.print("Left scan:", distance)

    else:
        brick.screen.print("Checking right wall")
        drive.turn(left, right, -SCAN_ANGLE)

        wait(100)

        distance = ultrasonic.distance()

        drive.turn(left, right, SCAN_ANGLE)

        brick.screen.print("Right scan:", distance)

    return distance


# ==========================================
# WALL FOLLOWING
# ==========================================

def follow_wall(left, right):
    """Follow a randomly chosen wall side for a limited number of steps."""

    global following_wall
    global clear_steps
    global forward_steps
    global follow_steps
    global wall_side

    # Start a new wall-following session
    if not following_wall:
        following_wall = True
        choose_wall_side()

    follow_steps += 1
    distance = ultrasonic.distance()

    brick.screen.clear()
    brick.screen.print("Following wall")
    brick.screen.print("Side:", wall_side)
    brick.screen.print("Front:", distance)
    brick.screen.print("Attempt:", follow_steps)

    # --------------------------------------
    # Maximum wall-following attempts
    # --------------------------------------

    if follow_steps > MAX_FOLLOW_STEPS:

        brick.screen.print("Wall follow limit")
        brick.screen.print("Returning to wander")

        # Turn away from the wall
        if wall_side == "left":
            drive.turn(left, right, -ESCAPE_ANGLE)
        else:
            drive.turn(left, right, ESCAPE_ANGLE)

        # Move away if the path is clear
        if ultrasonic.distance() > WALL_DETECTION_DISTANCE:
            drive.straight(left, right, ESCAPE_DISTANCE)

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

        # Turn so the chosen wall stays on the chosen side
        if wall_side == "left":
            drive.turn(left, right, -90)
        else:
            drive.turn(left, right, 90)

        clear_steps = 0
        forward_steps = 0
        return

    # --------------------------------------
    # Periodically check the chosen wall side
    # --------------------------------------

    if forward_steps >= SCAN_INTERVAL:

        forward_steps = 0
        side_distance = check_side_wall(left, right)

        # Wall potentially lost
        if side_distance > MAX_WALL_DISTANCE:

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
            wall_distance = side_distance * 0.7071

            # Too close to the wall
            if wall_distance < TARGET_WALL_DISTANCE - WALL_TOLERANCE:

                brick.screen.print("Too close")

                # Steer away from the wall
                if wall_side == "left":
                    drive.turn(left, right, -CORRECTION_ANGLE)
                else:
                    drive.turn(left, right, CORRECTION_ANGLE)

            # Too far from the wall
            elif wall_distance > TARGET_WALL_DISTANCE + WALL_TOLERANCE:

                brick.screen.print("Too far")

                # Steer toward the wall
                if wall_side == "left":
                    drive.turn(left, right, CORRECTION_ANGLE)
                else:
                    drive.turn(left, right, -CORRECTION_ANGLE)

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
    global wall_side

    following_wall = False
    clear_steps = 0
    forward_steps = 0
    follow_steps = 0
    wall_side = None