#!/usr/bin/env pybricks-micropython

# Paul's section

from pybricks.hubs import EV3Brick
from pybricks.ev3devices import UltrasonicSensor
from pybricks.parameters import Port
from pybricks.tools import wait

import drive

brick = EV3Brick()

ultrasonic = UltrasonicSensor(Port.S2)

# Wall configuration (mm)
WALL_DETECTION_DISTANCE = 200
FRONT_BLOCKED_DISTANCE = 170
FRONT_CLEARANCE = 140

TARGET_WALL_DISTANCE = 150
WALL_TOLERANCE = 40
OPENING_DISTANCE = 280

# Movement configuration
STEP_DISTANCE = 75
CORRECTION_ANGLE = 5
SCAN_INTERVAL = 2

# Number of forward steps after entering a hallway
HALLWAY_STEPS = 2

# Wall tracking state
following_wall = False
forward_steps = 0
entry_steps = 0
just_entered = False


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
# SAFE FORWARD MOVEMENT
# ==========================================

def move_forward(left, right):
    """Move forward while maintaining front clearance."""

    global forward_steps

    distance = ultrasonic.distance()

    if distance <= FRONT_BLOCKED_DISTANCE:
        return False

    # Shorten movement when approaching a wall
    step = min(STEP_DISTANCE, distance - FRONT_CLEARANCE)

    drive.straight(left, right, step)

    forward_steps += 1

    return True


# ==========================================
# WALL FOLLOWING
# ==========================================

def follow_wall(left, right):
    """Follow the right wall through the maze."""

    global following_wall
    global forward_steps
    global entry_steps
    global just_entered

    # Begin a new wall-following session
    if not following_wall:

        following_wall = True

        # Check the right side immediately
        forward_steps = SCAN_INTERVAL

    front_distance = ultrasonic.distance()

    brick.screen.clear()
    brick.screen.print("Following right")
    brick.screen.print("Front:", front_distance)

    # --------------------------------------
    # Continue entering a hallway
    # --------------------------------------

    if entry_steps > 0:

        if front_distance > FRONT_BLOCKED_DISTANCE:

            brick.screen.print("Entering hallway")

            if move_forward(left, right):
                entry_steps -= 1

            return

        else:

            entry_steps = 0

    # --------------------------------------
    # Move straight without unnecessary scans
    # --------------------------------------

    if (
        front_distance > FRONT_BLOCKED_DISTANCE
        and forward_steps < SCAN_INTERVAL
    ):

        brick.screen.print("Moving straight")

        move_forward(left, right)

        return

    # --------------------------------------
    # Check the right side
    # --------------------------------------

    brick.screen.print("Checking right")

    drive.turn(left, right, -90)

    wait(150)

    reading_one = ultrasonic.distance()

    wait(100)

    reading_two = ultrasonic.distance()

    right_distance = min(reading_one, reading_two)

    brick.screen.print("Right:", right_distance)

    forward_steps = 0

    # --------------------------------------
    # Opening on the right
    # --------------------------------------

    if right_distance > OPENING_DISTANCE:

        # If we just entered a hallway and
        # there is still no nearby wall,
        # return to wandering in open space.
        if (
            just_entered
            and front_distance > FRONT_BLOCKED_DISTANCE
        ):

            drive.turn(left, right, 90)

            brick.screen.print("Open space")
            brick.screen.print("Wandering")

            reset_tracking()

            return

        brick.screen.print("Right opening")
        brick.screen.print("Turning into hallway")

        # Already facing right from the scan.
        # No additional turning is necessary.

        entry_steps = HALLWAY_STEPS
        just_entered = True

        return

    # --------------------------------------
    # Right wall still exists
    # --------------------------------------

    just_entered = False

    # Restore original heading
    drive.turn(left, right, 90)

    front_distance = ultrasonic.distance()

    # --------------------------------------
    # Front and right are blocked
    # --------------------------------------

    if front_distance <= FRONT_BLOCKED_DISTANCE:

        brick.screen.print("Wall ahead")
        brick.screen.print("Turning left")

        drive.turn(left, right, 90)

        forward_steps = 0

        return

    # --------------------------------------
    # Small wall-distance corrections
    # --------------------------------------

    if right_distance < TARGET_WALL_DISTANCE - WALL_TOLERANCE:

        brick.screen.print("Too close")

        # Steer slightly left
        drive.turn(left, right, CORRECTION_ANGLE)

    elif right_distance > TARGET_WALL_DISTANCE + WALL_TOLERANCE:

        brick.screen.print("Too far")

        # Steer slightly right
        drive.turn(left, right, -CORRECTION_ANGLE)

    else:

        brick.screen.print("Good distance")

    # --------------------------------------
    # Continue forward
    # --------------------------------------

    move_forward(left, right)


# ==========================================
# RESET WALL TRACKING
# ==========================================

def reset_tracking():
    """Return to wandering."""

    global following_wall
    global forward_steps
    global entry_steps
    global just_entered

    following_wall = False
    forward_steps = 0
    entry_steps = 0
    just_entered = False