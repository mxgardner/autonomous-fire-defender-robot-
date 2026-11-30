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
WALL_TOLERANCE = 50
MAX_WALL_DISTANCE = 350

# Movement configuration (mm)
STEP_DISTANCE = 100
BACKOFF_DISTANCE = 50
HALLWAY_STEP_DISTANCE = 100

# Turning configuration (degrees)
CORRECTION_ANGLE = 8
SCAN_ANGLE = 45

# Check the right wall every 3 forward steps
SCAN_INTERVAL = 3

# Wall tracking state
following_wall = False
forward_steps = 0


# ==========================================
# WALL DETECTION
# ==========================================

def detect_wall():
    """Detect a wall or continue following one."""

    return (
        following_wall
        or ultrasonic.distance() <= WALL_DETECTION_DISTANCE
    )


# ==========================================
# CHECK RIGHT WALL
# ==========================================

def check_right_wall(left, right):
    """Scan the right wall and return to heading."""

    brick.screen.print("Checking right wall")

    drive.turn(left, right, -SCAN_ANGLE)

    wait(150)

    first_reading = ultrasonic.distance()

    wait(100)

    second_reading = ultrasonic.distance()

    # Use the closer reading to reduce false openings
    distance = min(first_reading, second_reading)

    drive.turn(left, right, SCAN_ANGLE)

    # Convert diagonal distance to side distance
    wall_distance = distance * 0.7071

    brick.screen.print("Right:", wall_distance)

    return wall_distance


# ==========================================
# ENTER HALLWAY
# ==========================================

def enter_hallway(left, right):
    """Turn right into a detected opening."""

    global forward_steps

    brick.screen.clear()
    brick.screen.print("Possible hallway")

    # Turn right into the opening
    drive.turn(left, right, -90)

    wait(150)

    # Confirm that the opening is clear
    if ultrasonic.distance() > WALL_DETECTION_DISTANCE:

        brick.screen.print("Entering hallway")

        drive.straight(left, right, HALLWAY_STEP_DISTANCE)

        # Continue following the right wall
        forward_steps = 0

    else:

        brick.screen.print("Opening blocked")

        # Restore original heading
        drive.turn(left, right, 90)

        forward_steps = 0


# ==========================================
# WALL FOLLOWING
# ==========================================

def follow_wall(left, right):
    """Smoothly follow the right wall."""

    global following_wall
    global forward_steps

    following_wall = True

    distance = ultrasonic.distance()

    brick.screen.clear()
    brick.screen.print("Following right wall")
    brick.screen.print("Front:", distance)
    brick.screen.print("Steps:", forward_steps)

    # --------------------------------------
    # Wall directly ahead
    # --------------------------------------

    if distance <= WALL_DETECTION_DISTANCE:

        brick.screen.print("Wall ahead")

        if distance < 100:
            drive.straight(left, right, -BACKOFF_DISTANCE)

        # Turn left to keep the wall on the right
        drive.turn(left, right, 90)

        forward_steps = 0

        return

    # --------------------------------------
    # Periodically check the right wall
    # --------------------------------------

    if forward_steps >= SCAN_INTERVAL:

        forward_steps = 0

        wall_distance = check_right_wall(left, right)

        # Opening detected
        if wall_distance > MAX_WALL_DISTANCE:

            enter_hallway(left, right)

            return

        # Too close to the right wall
        elif wall_distance < TARGET_WALL_DISTANCE - WALL_TOLERANCE:

            brick.screen.print("Adjusting left")

            drive.turn(left, right, CORRECTION_ANGLE)

        # Too far from the right wall
        elif wall_distance > TARGET_WALL_DISTANCE + WALL_TOLERANCE:

            brick.screen.print("Adjusting right")

            drive.turn(left, right, -CORRECTION_ANGLE)

        else:

            brick.screen.print("Good distance")

    # --------------------------------------
    # Continue moving forward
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
    global forward_steps

    following_wall = False
    forward_steps = 0