# =============================================================================
# ORIGIN: NEW
#   Subclass of the old project's Calibrator (legacy/calibrator.py, unchanged).
#   Only _calibrate_digit is replaced; closing to the limit, saving and loading
#   the file are still the old code.
# =============================================================================
"""Calibration that is safe for a tendon-driven hand.

The old calibration closes each digit until it stalls and then *opens* it
until it stalls. With tendons and return springs the opening direction never
stalls: the motor just unwinds the string until the timeout, the string goes
slack and can jump off the pulley.

This version closes until stall (old code), then drives back to the start
position, at the same max speed (profile_velocity) as normal operation. The hand must be fully open when calibration starts, so the
start position is the open limit ("max" is set to "start"; the driver does
not use "max" anyway).
"""

import time

from hand_driver.legacy.calibrator import Calibrator


class TendonSafeCalibrator(Calibrator):

    def __init__(self, hand, velocity=0, timeout_per_digit=3.0, torque_nm=0.28):
        super().__init__(hand, timeout_per_digit=timeout_per_digit)
        # Same max speed as normal operation (profile_velocity), both when
        # closing and when going back. The old _move_to_limit uses
        # set_velocity(200), which ends up at the motor's maximum speed.
        self.velocity = velocity  # Profile_Velocity units (0.229 rpm)
        # The old _move_to_limit always uses 0.28 Nm. If the return springs are
        # stronger than that, the digit stalls early and "closed" is recorded
        # too soon. torque_nm replaces the 0.28 without changing the old file.
        self.torque_nm = torque_nm

    def _calibrate_digit(self, digit, digit_name):
        motor = digit.motor
        start_pos = motor.get_position()
        print(f"  Start (open) position: {start_pos}")

        print(f"  Closing {digit_name} (max {self.torque_nm:.2f} Nm)...")
        # Replace the old fixed torque (0.28 Nm) and speed (200) with ours,
        # without changing the old file.
        original_limit = motor.set_torque_limit
        motor.set_torque_limit = lambda _old_value: original_limit(self.torque_nm)
        motor.set_velocity = lambda _old_value: motor.write_control_table(
            "Profile_Velocity", self.velocity)
        try:
            min_pos = self._move_to_limit(digit, "close", start_pos)  # old code
        finally:
            del motor.set_torque_limit  # back to the motor's normal methods
            del motor.set_velocity
        print(f"  Min position (closed): {min_pos}")

        print(f"  Returning {digit_name} to the start position...")
        motor.write_control_table("Profile_Velocity", self.velocity)
        motor.set_position(start_pos)
        deadline = time.time() + 10.0
        while time.time() < deadline and abs(motor.get_position() - start_pos) > 20:
            time.sleep(0.05)

        return {"start": start_pos, "min": min_pos, "max": start_pos}
