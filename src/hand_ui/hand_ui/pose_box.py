# =============================================================================
# ORIGIN: NEW. Nothing from the old project.
#   Uses the old project's MotionLibrary (legacy/motion_editor_lib.py,
#   unchanged) to save and load the pose, so the pose is an ordinary preset in
#   the "Preshape Library" tab and can also be edited in the "Preshape Editor".
# =============================================================================
"""Exact, saved start pose for one grasp mode (used for Cable Pinch).

Why: hand_driver_node starts with the preshape = wherever the motors happen
to be, and "Close hand" only closes the thumb and index flexion. Without a
fixed start pose the pinch (especially thumb abduction) is different every
run. This box keeps one start pose for all 7 motors in a file and sends it
when you press "Close hand" (see close_from_start_pose).
"""

import time

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QCheckBox, QGridLayout, QGroupBox, QHBoxLayout, QLabel, QPushButton,
    QSlider, QVBoxLayout,
)

from hand_driver.hand_layout import DIGITS
from hand_ui.legacy.motion_editor_lib import MotionLibrary, MotionMetadata

DIGIT_LABELS = {
    "finger_0": "Index flexion",
    "finger_1": "Middle flexion",
    "finger_2": "Ring flexion",
    "finger_3": "Pinky flexion",
    "thumb_flexion": "Thumb flexion",
    "thumb_abduction": "Thumb abduction",
    "index_abduction": "Index abduction",
}

# Slider resolution: 0..SLIDER_STEPS maps to 0..1, so one step = 0.001.
# Arrow keys move one step, Page Up/Down ten steps, the mouse wheel three.
SLIDER_STEPS = 1000

# "Close hand" for this grasp: go to the saved start pose and wait until the
# hand is there, i.e. every motor is within REACH_TOLERANCE, OR the hand has
# stopped moving (no motor moved more than STILL_MOTION for STILL_SECONDS).
# A real finger often stops a little short of the goal (return springs,
# tendon friction), so "stopped" counts as there; the message then shows how
# far each motor is off. Still moving after REACH_TIMEOUT s: cancelled.
# Then wait SETTLE_SECONDS more and close.
REACH_TOLERANCE = 0.02
STILL_MOTION = 0.005
STILL_SECONDS = 0.5
REACH_TIMEOUT = 5.0
SETTLE_SECONDS = 2.0

# The torques stored in a preset are ignored by the driver (see
# legacy_adapters.RosMotionPlayer), but the old editor expects the field.
_DEFAULT_TORQUE = 0.25


class StartPoseBox(QGroupBox):
    """Seven fine sliders (0 = open, 1 = closed) + take / save, and the
    "go to start pose -> wait -> close" sequence used by Close hand."""

    def __init__(self, bridge, preset_name):
        super().__init__(f"{preset_name}: start pose (saved in the Preshape Library)")
        self.bridge = bridge
        self.preset_name = preset_name
        self.library = MotionLibrary()
        self.latest_joints = None  # set by update_measured()
        self._going_since = None   # time Close hand was pressed (going to the pose)
        self._close_at = None      # time to send "close" (after SETTLE_SECONDS)
        self._still_ref = None     # (time, positions) to detect "stopped moving"
        self._settle_note = ""     # how far the motors are off, shown while waiting
        self._unsaved = False      # sliders changed since the last save/load

        layout = QVBoxLayout(self)

        grid = QGridLayout()
        for col, text in enumerate(["Motor", "Start pose (0 open .. 1 closed)", "Pose", "Now"]):
            grid.addWidget(QLabel(f"<b>{text}</b>"), 0, col)
        self.sliders = {}
        self.value_labels = {}
        self.measured_labels = {}
        for row, digit in enumerate(DIGITS, start=1):
            slider = QSlider(Qt.Horizontal)
            slider.setRange(0, SLIDER_STEPS)
            slider.setSingleStep(1)      # arrow keys: 0.001
            slider.setPageStep(10)       # Page Up/Down and clicking the track: 0.01
            slider.setMinimumWidth(300)
            slider.setMinimumHeight(24)
            slider.valueChanged.connect(
                lambda _v, d=digit: self._on_slider_changed(d))
            value_label = QLabel("0.000")
            value_label.setMinimumWidth(45)
            measured = QLabel("-")
            measured.setMinimumWidth(45)
            grid.addWidget(QLabel(DIGIT_LABELS[digit]), row, 0)
            grid.addWidget(slider, row, 1)
            grid.addWidget(value_label, row, 2)
            grid.addWidget(measured, row, 3)
            self.sliders[digit] = slider
            self.value_labels[digit] = value_label
            self.measured_labels[digit] = measured
        grid.setColumnStretch(1, 1)
        grid.setVerticalSpacing(8)
        grid.setHorizontalSpacing(12)
        layout.addLayout(grid)

        tip = QLabel("Fine adjust: click a slider, then use the arrow keys (0.001) "
                     "or Page Up/Down (0.01).")
        tip.setStyleSheet("color:#666;")
        layout.addWidget(tip)

        self.live_checkbox = QCheckBox("Send live (the hand follows the sliders)")
        layout.addWidget(self.live_checkbox)

        buttons = QHBoxLayout()
        take_btn = QPushButton("Use current hand position")
        take_btn.setToolTip("Copy the measured position of all 7 motors to the sliders")
        take_btn.clicked.connect(self.take_current)
        save_btn = QPushButton("Save")
        save_btn.clicked.connect(self.save)
        reload_btn = QPushButton("Reload")
        reload_btn.setToolTip(
            f"Load '{preset_name}' from the Preshape Library again "
            f"(e.g. after editing it in the Preshape Editor)")
        reload_btn.clicked.connect(self.load)
        for button in (take_btn, save_btn, reload_btn):
            buttons.addWidget(button)
        layout.addLayout(buttons)

        self.info = QLabel()
        self.info.setStyleSheet("color:#666;")
        self.info.setWordWrap(True)
        layout.addWidget(self.info)

        self.load()

    # Values ------------------------------------------------------------------

    def pose(self):
        return {digit: slider.value() / SLIDER_STEPS
                for digit, slider in self.sliders.items()}

    def set_pose(self, positions):
        for digit, slider in self.sliders.items():
            if digit in positions:
                value = max(0.0, min(1.0, float(positions[digit])))
                slider.blockSignals(True)  # do not send live while loading
                slider.setValue(int(round(value * SLIDER_STEPS)))
                slider.blockSignals(False)
                self._show_value(digit)

    def _show_value(self, digit):
        self.value_labels[digit].setText(f"{self.sliders[digit].value() / SLIDER_STEPS:.3f}")

    def _on_slider_changed(self, digit):
        self._show_value(digit)
        self._mark_unsaved()
        if self.live_checkbox.isChecked():
            self.bridge.publish_preshape(self.pose())

    def _mark_unsaved(self):
        self._unsaved = True
        self.info.setText("Changed - not saved yet.")

    # Buttons -----------------------------------------------------------------

    def close_from_start_pose(self):
        """Close hand for this grasp: start pose -> wait -> close.

        1. Load the SAVED pose (not whatever the sliders show) and send it as
           the preshape. "open" is sent too: hand_driver_node only moves a
           finger to its preshape while it is OPEN, so a running grasp is
           released first.
        2. _check_reached() waits until all 7 motors are at the pose, then
           SETTLE_SECONDS more, then sends "close".
        """
        self.cancel()
        had_unsaved = self._unsaved
        if not self.load():
            return  # load() already says why (e.g. nothing saved yet)
        self.bridge.publish_preshape(self.pose())
        self.bridge.publish_grasp_command("open")
        self._going_since = time.monotonic()
        self._still_ref = None
        note = " (unsaved slider changes were replaced by the saved pose)" if had_unsaved else ""
        self.info.setText("Going to the saved start pose..." + note)

    def cancel(self, reason=None):
        """Stop a running start pose -> close sequence (Open hand, E-stop, ...)."""
        if (self._going_since is not None or self._close_at is not None) and reason:
            self.info.setText(reason)
        self._going_since = None
        self._close_at = None

    def busy(self):
        return self._going_since is not None or self._close_at is not None

    def take_current(self):
        if self.latest_joints is None:
            self.info.setText("No /hand/joint_states yet - is hand_driver_node running?")
            return
        self.set_pose(self.latest_joints)
        self._mark_unsaved()

    def save(self):
        positions = self.pose()
        torques = {digit: _DEFAULT_TORQUE for digit in DIGITS}
        # Two identical keyframes: playing it in the Preshape Library just
        # holds the pose, like the old project's presets.
        keyframes = [(0.0, positions, torques), (1.0, positions, torques)]
        metadata = MotionMetadata(
            name=self.preset_name, duration=1.0, easing="ease_in_out_cubic",
            repeat=1, loop=False,
            description="Start pose for the grasp tab (saved from the Grasp tab)")
        if self.library.save_motion(self.preset_name, keyframes, metadata):
            self._unsaved = False
            self.info.setText(f"Saved as '{self.preset_name}' in {self.library.directory}")
        else:
            self.info.setText("Could not save (see terminal).")

    def load(self):
        """Load the saved pose into the sliders. Returns True if it worked."""
        if self.preset_name not in self.library.list_motions():
            self.info.setText(
                "No saved start pose yet. Move the hand to the right pose, press "
                "'Use current hand position' and then 'Save'.")
            return False
        loaded = self.library.load_motion(self.preset_name)
        if not loaded or not loaded[0]:
            self.info.setText("Could not load the saved pose (see terminal).")
            return False
        keyframes = loaded[0]
        # Use the last keyframe = where the preset ends.
        self.set_pose(keyframes[-1].get("positions", {}))
        self._unsaved = False
        self.info.setText(f"Loaded '{self.preset_name}' from the Preshape Library.")
        return True

    # Called by GraspTab.refresh ------------------------------------------------

    def update_measured(self, joints, fresh):
        if not fresh:
            self.latest_joints = None
            for label in self.measured_labels.values():
                label.setText("-")
            self.cancel("Cancelled: no /hand/joint_states (is hand_driver_node running?).")
            return
        self.latest_joints = dict(zip(DIGITS, joints))
        for digit, label in self.measured_labels.items():
            label.setText(f"{self.latest_joints[digit]:.3f}")
        self._check_reached()

    def _check_reached(self):
        """Runs the start pose -> wait -> close sequence (20 times a second)."""
        now = time.monotonic()

        # Step 2: at the pose, waiting SETTLE_SECONDS before closing
        if self._close_at is not None:
            left = self._close_at - now
            if left > 0:
                self.info.setText(
                    f"At start pose. Closing in {left:.1f} s...{self._settle_note}")
                return
            self._close_at = None
            self.bridge.publish_grasp_command("close")
            self.info.setText("Closing.")
            return

        # Step 1: going to the pose
        if self._going_since is None:
            return
        pose = self.pose()
        joints = self.latest_joints
        off = {d: joints[d] - pose[d] for d in DIGITS
               if abs(joints[d] - pose[d]) > REACH_TOLERANCE}
        off_text = ", ".join(f"{DIGIT_LABELS[d]} {err:+.3f}" for d, err in off.items())

        # Has the hand stopped moving?
        if (self._still_ref is None or
                any(abs(joints[d] - self._still_ref[1][d]) > STILL_MOTION for d in DIGITS)):
            self._still_ref = (now, dict(joints))
        stopped = now - self._still_ref[0] >= STILL_SECONDS

        if not off or stopped:
            self._going_since = None
            self._close_at = now + SETTLE_SECONDS
            self._settle_note = (
                f"  (stopped short of the pose: {off_text})" if off else "")
            self.info.setText(
                f"At start pose. Closing in {SETTLE_SECONDS:.1f} s...{self._settle_note}")
        elif now - self._going_since > REACH_TIMEOUT:
            self._going_since = None
            self.info.setText(
                "Still moving after {:.0f} s, so the hand did NOT close. Off: {}. "
                "Is something blocking?".format(REACH_TIMEOUT, off_text))
