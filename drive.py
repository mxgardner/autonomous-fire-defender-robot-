#!/usr/bin/env pybricks-micropython

from math import pi
from pybricks.tools import wait, StopWatch
from pybricks.hubs import EV3Brick

import config as cfg

brick = EV3Brick()


# ==========================================
# STRAIGHT MOVEMENT
# ==========================================

def straight(left, right, distance):
    """Drive straight using motor encoder feedback."""

    target = distance * 360 / (pi * cfg.WHEEL_DIAMETER)

    left_start = left.angle()
    right_start = right.angle()

    kp = 0.8
    speed = cfg.SPEED

    timer = StopWatch()
    timeout = 3000 + 3000 * abs(target) / speed

    try:
        while True:

            # Measure each wheel's rotation
            left_moved = left.angle() - left_start
            right_moved = right.angle() - right_start

            traveled = (left_moved + right_moved) / 2

            remaining = target - traveled

            # Calculate error between the two wheels
            error = left_moved - right_moved

            # Stop when destination is reached
            if abs(remaining) <= 2:
                break

            # Calculate steering correction
            correction = kp * error

            # Slow down near destination
            base = max(-speed * 0.7,
                       min(speed * 0.7, 4 * remaining))

            # Limit steering correction
            correction = max(-speed / 2,
                             min(speed / 2, correction))

            # Apply corrected motor speeds
            left_speed = base - correction
            right_speed = base + correction

            left.run(max(-speed, min(speed, left_speed)))
            right.run(max(-speed, min(speed, right_speed)))

            if timer.time() > timeout:
                raise RuntimeError("Straight movement timed out")

            wait(20)

    finally:
        left.hold()
        right.hold()


# ==========================================
# INDIVIDUAL WHEEL MOVEMENT
# ==========================================

def move_wheels(left, right, left_angle, right_angle):
    """Rotate each wheel by a specified number of degrees."""

    timer = StopWatch()

    timeout = (
        3000 + 3000 *
        max(abs(left_angle), abs(right_angle)) / cfg.SPEED
    )

    try:
        # Start both motors without blocking
        left.run_angle(cfg.SPEED, left_angle, wait=False)
        right.run_angle(cfg.SPEED, right_angle, wait=False)

        # Wait until both motors finish
        while not (left.control.done() and right.control.done()):

            if timer.time() > timeout:
                raise RuntimeError("Motor movement timed out")

            wait(10)

    finally:
        left.hold()
        right.hold()

    wait(100)


# ==========================================
# ENCODER-BASED TURNING
# ==========================================

def turn(left, right, angle):
    """Turn the robot using motor encoders."""

    # Convert robot turning angle to wheel rotation
    wheel_angle = (
        cfg.AXLE_TRACK * angle / cfg.WHEEL_DIAMETER
    )

    brick.screen.clear()
    brick.screen.print("Turning...")
    brick.screen.print("Angle:", angle)
    brick.screen.print("Wheel:", wheel_angle)

    # Rotate wheels in opposite directions
    move_wheels(
        left,
        right,
        -wheel_angle,
        wheel_angle
    )


# ==========================================
# STOP MOVEMENT
# ==========================================

def stop(left, right):
    """Stop both wheel motors."""

    left.brake()
    right.brake()