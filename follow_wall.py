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

# Movement configuration (mm)
STEP_DISTANCE = 50
BACKOFF_DISTANCE = 50
HALLWAY_STEP_DISTANCE = 100

# Turning configuration (degrees)
CORRECTION_ANGLE = 15
SCAN_ANGLE = 90

# Wall checking configuration
SCAN_INTERVAL = 1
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
        or ultrasonic.distance() <= WALL_DETECTION_DISTANCE
    )


# ==========================================
# CHECK RIGHT WALL
# ==========================================

def check_right_wall(left, right):
    """Look right, measure distance, and restore heading."""

    brick.screen.print("Checking right wall")

    # Turn right
    drive.turn(left, right, -SCAN_ANGLE)

    wait(100)

    # Measure distance to right wall
    distance = ultrasonic.distance()

    # Return to original heading
    drive.turn(left, right, SCAN_ANGLE)

    brick.screen.print("Right scan:", distance)

    return distance


# ==========================================
# ENTER HALLWAY
# ==========================================

def enter_hallway(left, right):
    """Turn right into an opening and check for a new wall."""

    global clear_steps
    global forward_steps

    brick.screen.clear()
    brick.screen.print("Opening detected")
    brick.screen.print("Entering hallway")

    # Turn right into the opening
    drive.turn(left, right, -90)

    wait(100)

    # Check that the hallway is clear
    if ultrasonic.distance() > WALL_DETECTION_DISTANCE:

        # Move into the hallway
        drive.straight(left, right, HALLWAY_STEP_DISTANCE)

        # Check for a new right wall
        right_distance = check_right_wall(left, right)

        if right_distance <= MAX_WALL_DISTANCE:

            brick.screen.print("New wall found")

            clear_steps = 0
            forward_steps = 0

        else:

            brick.screen.print("Open space")
            brick.screen.print("Returning to wander")

            reset_tracking()

    else:

        # Opening is blocked
        brick.screen.print("Hallway blocked")

        # Return to original heading
        drive.turn(left, right, 90)

        clear_steps = 0
        forward_steps = 0


# ==========================================
# WALL FOLLOWING
# ==========================================

def follow_wall(left, right):
    """Follow the right wall and enter detected openings."""

    global following_wall
    global clear_steps
    global forward_steps

    following_wall = True

    distance = ultrasonic.distance()

    brick.screen.clear()
    brick.screen.print("Following right wall")
    brick.screen.print("Front:", distance)

    # --------------------------------------
    # Wall directly ahead
    # --------------------------------------

    if distance <= WALL_DETECTION_DISTANCE:

        brick.screen.print("Wall ahead")

        # Back away if extremely close
        if distance < 100:

            drive.straight(left, right, -BACKOFF_DISTANCE)

        # Turn left to keep wall on the right
        drive.turn(left, right, 90)

        clear_steps = 0
        forward_steps = 0

        return

    # --------------------------------------
    # Check the right wall
    # --------------------------------------

    if forward_steps >= SCAN_INTERVAL:

        forward_steps = 0

        right_distance = check_right_wall(left, right)

        # ----------------------------------
        # Detect a possible hallway opening
        # ----------------------------------

        if right_distance > MAX_WALL_DISTANCE:

            clear_steps += 1

            brick.screen.print("Possible opening")
            brick.screen.print("Checks:", clear_steps)

            # Confirm that the wall is gone
            if clear_steps >= MAX_CLEAR_STEPS:

                enter_hallway(left, right)

                return

        else:

            clear_steps = 0

            # Scanning at 90 degrees gives
            # the approximate side distance
            wall_distance = right_distance

            # Too close to the right wall
            if wall_distance < TARGET_WALL_DISTANCE - WALL_TOLERANCE:

                brick.screen.print("Too close")

                # Turn left away from wall
                drive.turn(left, right, CORRECTION_ANGLE)

            # Too far from the right wall
            elif wall_distance > TARGET_WALL_DISTANCE + WALL_TOLERANCE:

                brick.screen.print("Too far")

                # Turn right toward wall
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

    following_wall = False
    clear_steps = 0
    forward_steps = 0