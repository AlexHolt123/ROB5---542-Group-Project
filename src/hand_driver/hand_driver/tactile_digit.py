# =============================================================================
# ORIGIN: NEW
#   No code is copied. Two things follow the old project so the old and new parts fit together:
#     - the 0 = open / 1 = closed position convention (motion.py, Motion)
#     - the 0.25 Nm default current limit
#   The state machine replaces the old Finger CLOSING/HOLDING logic, which
#   detected contact by "motor stopped moving" instead of tactile sensors.
# =============================================================================
"""Per-finger state machine that hands a finger over to the tactile force controller.

All positions are normalized like in the old RoboticHand code:
    0.0 = fully open (calibrated "start" position)
    1.0 = fully closed (calibrated "min" position)

The finger goes through these states:

    OPEN      Finger sits at its preshape position (set from the UI).
    APPROACH  Finger closes slowly with a low current limit until
              grasp_control_node reports contact (target_force > 0).
    FORCE     Finger position is nudged by /tactile/actuator_command from
              force_controller_node (+1 = close, -1 = open).
    RELEASE   Finger returns to its preshape, then goes back to OPEN.

"""

from dataclasses import dataclass


OPEN = 0
APPROACH = 1
FORCE = 2
RELEASE = 3

STATE_NAMES = {
    OPEN: "OPEN",
    APPROACH: "APPROACH",
    FORCE: "FORCE",
    RELEASE: "RELEASE",
}


@dataclass
class DigitSettings:
    """Tuning values shared by all tactile fingers (ROS parameters in the node)."""

    # How fast the goal moves while searching for contact [normalized/s].
    approach_speed: float = 0.25
    # How fast the goal moves at actuator_command = +-1 [normalized/s].
    force_speed: float = 0.50
    # Max distance the goal may run ahead of the measured position.
    # Prevents the goal from winding up while the finger is blocked.
    max_goal_lead: float = 0.10
    # Time without contact before FORCE falls back to APPROACH [s].
    contact_loss_timeout: float = 0.30
    # actuator_command older than this is treated as 0 [s].
    command_timeout: float = 0.25
    # RELEASE is done when the finger is this close to its preshape.
    release_tolerance: float = 0.03
    # RELEASE gives up waiting after this long [s].
    release_timeout: float = 5.0
    # How fast the goal moves back to the preshape when opening [normalized/s].
    # Slow enough that the return springs can keep the tendon tight.
    release_speed: float = 0.30
    # Current limits per state [Nm] (converted to Goal_Current on the motor).
    preshape_torque_nm: float = 0.25
    approach_torque_nm: float = 0.15
    force_torque_nm: float = 0.40


def clamp(value, low, high):
    """Clamp value to [low, high]."""
    return max(low, min(high, value))


class TactileDigit:
    """State machine for one finger that has a force sensor."""

    def __init__(self, name, settings):
        self.name = name
        self.settings = settings
        self.state = OPEN
        self.preshape = 0.0
        self.goal = 0.0
        self.torque_nm = settings.preshape_torque_nm
        self._lost_timer = 0.0
        self._release_timer = 0.0

    # Commands -------------------------------------------------------------

    def set_preshape(self, value):
        """Set the open/start position used in OPEN and RELEASE."""
        self.preshape = clamp(float(value), 0.0, 1.0)

    def close(self, measured):
        """Start searching for contact from the current position."""
        if self.state in (OPEN, RELEASE):
            self.state = APPROACH
            self.goal = clamp(measured, self.preshape, 1.0)
            self._lost_timer = 0.0

    def open(self):
        """Return to the preshape position."""
        if self.state != OPEN:
            self.state = RELEASE
            self._release_timer = 0.0

    def reset(self, measured):
        """Jump straight to OPEN, e.g. after an emergency stop."""
        self.state = OPEN
        self.goal = measured
        self._lost_timer = 0.0

    # Update ---------------------------------------------------------------

    def step(self, dt, measured, target_force, command, command_age):
        """Advance one control cycle.

        Args:
            dt: Time since last step [s].
            measured: Measured normalized position of the finger.
            target_force: This finger's value from /tactile/target_force [N].
            command: This finger's value from /tactile/actuator_command [-1, 1].
            command_age: Seconds since the last actuator_command arrived.

        Returns:
            (goal, torque_nm): normalized goal position and current limit.
        """
        s = self.settings

        if self.state == OPEN:
            self.goal = self.preshape
            self.torque_nm = s.preshape_torque_nm

        elif self.state == APPROACH:
            self.torque_nm = s.approach_torque_nm
            if target_force > 0.0:
                # grasp_control_node has detected contact on this finger.
                self.state = FORCE
                self._lost_timer = 0.0
                self.torque_nm = s.force_torque_nm
            else:
                self.goal = self._limit(self.goal + s.approach_speed * dt,
                                        measured)

        elif self.state == FORCE:
            self.torque_nm = s.force_torque_nm
            if target_force <= 0.0:
                self._lost_timer += dt
                if self._lost_timer >= s.contact_loss_timeout:
                    # Contact gone: search again from where we are.
                    self.state = APPROACH
                    self.goal = clamp(measured, self.preshape, 1.0)
                    self.torque_nm = s.approach_torque_nm
                    return self.goal, self.torque_nm
            else:
                self._lost_timer = 0.0

            if command_age > s.command_timeout:
                command = 0.0  # Stale command: hold position.
            command = clamp(command, -1.0, 1.0)
            self.goal = self._limit(self.goal + command * s.force_speed * dt,
                                    measured)

        elif self.state == RELEASE:
            # Ramp back to the preshape instead of jumping there, so the motor
            # does not unwind the tendon faster than the springs open the finger.
            step = s.release_speed * dt
            if self.goal > self.preshape:
                self.goal = max(self.preshape, self.goal - step)
            else:
                self.goal = min(self.preshape, self.goal + step)
            self.torque_nm = s.preshape_torque_nm
            self._release_timer += dt
            if (abs(measured - self.preshape) <= s.release_tolerance
                    or self._release_timer >= s.release_timeout):
                self.state = OPEN

        return self.goal, self.torque_nm

    def _limit(self, goal, measured):
        """Keep the goal inside [preshape, 1] and close to the measured position."""
        lead = self.settings.max_goal_lead
        goal = clamp(goal, measured - lead, measured + lead)
        return clamp(goal, self.preshape, 1.0)
