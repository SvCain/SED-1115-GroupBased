
"""
Unit tests for the inverse kinematics calculations.

SED1115 Group Project - Brachiograph
Author: Elliot Frith

Tests the arm geometry, servo angle calculations,
coordinate accuracy and movement boundaries.

These tests can be performed on a computer without
connecting the Raspberry Pi Pico or brachiograph.
"""

import unittest

# Import the mathematical functions that need to be tested
from inverse_kinematics import (
    arm_angles,
    forward_kinematics,
    inverse_kinematics
)


class TestInverseKinematics(unittest.TestCase):

    def test_known_arm_angles(self):
        # Use the known coordinates and angles from Lab 8
        # to check the accuracy of the geometry calculations
        alpha, beta = arm_angles(-50, 139.5, 139.4, 73)

        self.assertAlmostEqual(alpha, 120.3, places=1)
        self.assertAlmostEqual(beta, 99.3, places=1)

    def test_servo_angles(self):
        # Verify that the geometric angles are correctly
        # converted into the required servo angles
        shoulder, elbow = inverse_kinematics(
            -50, 139.5, 100, 100
        )

        self.assertAlmostEqual(shoulder, 60.22, places=2)
        self.assertAlmostEqual(elbow, 30.05, places=2)

    def test_forward_kinematics(self):
        # Check that the calculated angles produce
        # the original target coordinates
        positions = [(100, 100), (100, 200), (200, 100)]

        for x, y in positions:
             # Calculate the angles needed to reach each point
            alpha, beta = arm_angles(-50, 139.5, x, y)

            # Convert the angles back into X/Y coordinates
            actual_x, actual_y = forward_kinematics(
                -50, 139.5, alpha, beta
            )

            # Check that the calculated coordinates match
            # the original coordinates
            self.assertAlmostEqual(actual_x, x, places=5)
            self.assertAlmostEqual(actual_y, y, places=5)

    def test_maximum_reach(self):
         # Both arm segments are 155 mm long, meaning
        # the theoretical maximum reach is 310 mm
        alpha, beta = arm_angles(-50, 139.5, 260, 139.5)

        # At full extension there should be no elbow bend
        self.assertAlmostEqual(alpha, 90, places=5)
        self.assertAlmostEqual(beta, 0, places=5)

    def test_unreachable_position(self):
        # Try reaching a point beyond the maximum arm length
        # The program should reject the requested position
        with self.assertRaises(ValueError):
            inverse_kinematics(-50, 139.5, 400, 100)

    def test_shoulder_position(self):
        # A target directly on the shoulder creates
        # an undefined calculation in this implementation
        with self.assertRaises(ValueError):
            inverse_kinematics(-50, 139.5, -50, 139.5)

    def test_invalid_arm_length(self):
        # Check that an invalid arm length is rejected
        with self.assertRaises(ValueError):
            arm_angles(-50, 139.5, 100, 100, 0, 155)

    def test_invalid_number(self):
        # Check that infinity cannot be used as a coordinate
        with self.assertRaises(ValueError):
            inverse_kinematics(-50, 139.5, float("inf"), 100)

        # Check that NaN (not a number) is also rejected
        with self.assertRaises(ValueError):
            inverse_kinematics(-50, 139.5, float("nan"), 100)

    def test_servo_limits(self):
        # This position is geometrically reachable but
        # requires a negative elbow servo command
        # The program should reject it
        with self.assertRaises(ValueError):
            inverse_kinematics(-50, 139.5, 0, 139.5)

# Run all the unit tests when this file is executed
if __name__ == "__main__":
    unittest.main()
