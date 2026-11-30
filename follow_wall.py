#!/usr/bin/env pybricks-micropython

# Paul's section

from random import randint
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

# Hallway configuration
HALLWAY_STEPS = 2

# Wandering configuration
MIN_FOLLOW_STEPS = 20
MAX_FOLLOW_STEPS = 25
WANDER_STEPS = 4

# Wall tracking state
following_wall = False
forward_steps = 0
entry_steps = 0
just_entered = False

# Behavior tracking
total_follow_steps = 0
follow_limit = 0
wander_remaining = 0


# ==========================================
# WALL DETECTION
# ==========================================

def detect_wall():
    """Detect walls while allowing occasional wandering."""

    global wander_remaining

    distance = ultrasonic.distance()

    # Obstacles always take priority
    if distance <= WALL_DETECTION_DISTANCE:

        wander_remaining = 0
        return True

    # Allow wandering when the path is clear
    if wander_remaining > 0:

        wander_remaining -= 1
        return False

    return following_wall


# ==========================================
# SAFE FORWARD MOVEMENT
# ==========================================

def move_forward(left, right):
    """Move forward while maintaining front clearance."""

    global forward_steps
    global total_follow_steps

    distance = ultrasonic.distance()

    if distance <= FRONT_BLOCKED_DISTANCE:
        return False

    step = min(
        STEP_DISTANCE,
        distance - FRONT_CLEARANCE
    )

    drive.straight(left, right, step)

    forward_steps += 1
    total_follow_steps += 1

    return True


# ==========================================
# RETURN TO WANDERING
# ==========================================

def start_wandering():
    """Temporarily switch back to wandering."""

    global wander_remaining

    reset_tracking()

    wander_remaining = WANDER_STEPS

    brick.screen.clear()
    brick.screen.print("Exploring room")
    brick.screen.print("Wandering")


# ==========================================
# WALL FOLLOWING
# ==========================================

def follow_wall(left, right):
    """Follow the right wall and explore openings."""

    global following_wall
    global forward_steps
    global entry_steps
    global just_entered
    global total_follow_steps
    global follow_limit

    # Start a new wall-following session
    if not following_wall:

        following_wall = True
        forward_steps = SCAN_INTERVAL
        total_follow_steps = 0

        # Randomize wall-following duration
        follow_limit = randint(
            MIN_FOLLOW_STEPS,
            MAX_FOLLOW_STEPS
        )

    front_distance = ultrasonic.distance()

    brick.screen.clear()
    brick.screen.print("Following right")
    brick.screen.print("Front:", front_distance)
    brick.screen.print("Steps:", total_follow_steps)
    brick.screen.print("Limit:", follow_limit)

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
    # Occasionally return to wandering
    # --------------------------------------

    if (
        total_follow_steps >= follow_limit
        and front_distance > WALL_DETECTION_DISTANCE
        and forward_steps < SCAN_INTERVAL
        and not just_entered
    ):

        start_wandering()

        return

    # --------------------------------------
    # Move straight without scanning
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

        # Return to wandering in open space
        if (
            just_entered
            and front_distance > WALL_DETECTION_DISTANCE
        ):

            drive.turn(left, right, 90)

            start_wandering()

            return

        brick.screen.print("Right opening")
        brick.screen.print("Entering hallway")

        # Already facing the opening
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

        drive.turn(left, right, CORRECTION_ANGLE)

    elif right_distance > TARGET_WALL_DISTANCE + WALL_TOLERANCE:

        brick.screen.print("Too far")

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
    """Reset all wall-following behavior."""

    global following_wall
    global forward_steps
    global entry_steps
    global just_entered
    global total_follow_steps
    global follow_limit
    global wander_remaining

    following_wall = False
    forward_steps = 0
    entry_steps = 0
    just_entered = False

    total_follow_steps = 0
    follow_limit = 0
    wander_remaining = 0