# =============================================================================
# ORIGIN: NEW
#   Blocks based on the old project (andersbloch09/RoboticHand @ dc51eb8) are
#   wrapped in ">>> FROM OLD PROJECT" / "<<< END FROM OLD PROJECT" comments.
#   SimMotor and set_goal_current are new.
# =============================================================================
"""Motor helpers: a simulated MX-64 and a RAM-based current limit setter.

SimMotor has the same methods as legacy.motor_MX_64.MX_64 that the driver and
the old Calibrator use, so the rest of the code does not care whether it talks
to real motors or not.
"""

# >>> FROM OLD PROJECT:
CURRENT_UNIT_MA = 3.361
KT_NM_PER_A = 1.463
# <<< END FROM OLD PROJECT


def nm_to_current_units(torque_nm):
    """Convert a torque in Nm to MX-64 current units."""
    # >>> FROM OLD PROJECT: motor_MX_64.py, MX_64.set_torque_limit
    # Same formula. Changed: clamps to 0..2047 instead of -2047..2047,
    # because Goal_Current in position mode is always positive.
    current_ma = torque_nm / KT_NM_PER_A * 1000.0
    return max(0, min(2047, int(current_ma / CURRENT_UNIT_MA)))
    # <<< END FROM OLD PROJECT


def set_goal_current(motor, torque_nm):
    """Set the current limit used by current-based position mode.

    The old code used set_torque_limit(), which writes Current_Limit. That is an
    EEPROM register, so torque has to be switched off to change it and the
    finger goes limp for a moment. Goal_Current is a RAM register and can be
    changed while the finger is holding an object, so the driver uses it when
    switching between states. Current_Limit is still set once at startup as a
    hard ceiling.
    """
    motor.write_control_table("Goal_Current", nm_to_current_units(torque_nm))


class SimMotor:
    """NEW: very small MX-64 stand-in that moves toward its goal at a fixed speed.

    Method names match legacy/motor_MX_64.py so the old Finger, ThumbDOF and
    Calibrator classes can use it without changes.
    """

    def __init__(self, dxl_id, start_position=2048, speed_ticks_per_s=2500.0):
        self.dxl_id = dxl_id
        self.position = float(start_position)
        self.goal = float(start_position)
        self.speed = speed_ticks_per_s
        self.torque_on = False
        self.goal_current = 0
        self.current_limit = 0

    # Methods used by the driver and by legacy Finger/ThumbDOF/Calibrator.
    def advance(self, dt):
        """Move toward the goal (only called in simulation)."""
        if not self.torque_on:
            return
        step = self.speed * dt
        error = self.goal - self.position
        if abs(error) <= step:
            self.position = self.goal
        else:
            self.position += step if error > 0 else -step

    def get_position(self):
        return int(round(self.position))

    def set_position(self, position):
        self.goal = float(int(position))

    def get_current(self):
        return 0

    def get_torque(self):
        return 0.0

    def set_current_based_position_mode(self, goal_current=None):
        if goal_current is not None:
            self.goal_current = goal_current

    def set_torque_limit(self, torque_nm):
        self.current_limit = nm_to_current_units(torque_nm)

    def set_velocity(self, velocity):
        pass

    def write_control_table(self, data_name, value):
        if data_name == "Goal_Current":
            self.goal_current = value

    def torque_enable(self):
        self.torque_on = True

    def torque_disable(self):
        self.torque_on = False
