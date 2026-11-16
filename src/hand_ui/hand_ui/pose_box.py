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
when you press "Go to start pose".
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

# "Go to start pose" reports when every motor is this close to the pose,
# or which motors are not after REACH_TIMEOUT seconds.
REACH_TOLERANCE = 0.02
REACH_TIMEOUT = 3.0

# The torques stored in a preset are ignored by the driver (see
# legacy_adapters.RosMotionPlayer), but the old editor expects the field.
_DEFAULT_TORQUE = 0.25


class StartPoseBox(QGroupBox):
    """Seven fine sliders (0 = open, 1 = closed) + go / take / save."""

    def __init__(self, bridge, preset_name):
        super().__init__(f"{preset_name}: start pose (saved in the Preshape Library)")
        self.bridge = bridge
        self.preset_name = preset_name
        self.library = MotionLibrary()
        self.latest_joints = None  # set by update_measured()
        self._going_since = None   # time "Go to start pose" was pressed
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
        self.go_btn = QPushButton("Go to saved start pose")
        self.go_btn.setMinimumHeight(32)
        self.go_btn.clicked.connect(self.go_to_pose)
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
        for button in (self.go_btn, take_btn, save_btn, reload_btn):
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

    def go_to_pose(self):
        """Move the hand to the SAVED start pose (not to whatever the sliders show).

        The saved pose is loaded into the sliders first, so after moving the
        sliders around (e.g. back to a rest pose with "Send live"), this still
        goes to the pose you saved.

        hand_driver_node only moves a finger to its preshape while the finger
        is OPEN. If a grasp is running (APPROACH / FORCE), "open" is sent too,
        so those fingers release to the start pose as well.
        """
        had_unsaved = self._unsaved
        if not self.load():
            return  # load() already says why (e.g. nothing saved yet)
        self.bridge.publish_preshape(self.pose())
        self.bridge.publish_grasp_command("open")
        self._going_since = time.monotonic()
        note = " (unsaved slider changes were replaced by the saved pose)" if had_unsaved else ""
        self.info.setText("Going to the saved start pose..." + note)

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
            return
        self.latest_joints = dict(zip(DIGITS, joints))
        for digit, label in self.measured_labels.items():
            label.setText(f"{self.latest_joints[digit]:.3f}")
        self._check_reached()

    def _check_reached(self):
        """After 'Go to start pose': say when the hand is there, or what is not."""
        pose = self.pose()
        off = [DIGIT_LABELS[d] for d in DIGITS
               if abs(self.latest_joints[d] - pose[d]) > REACH_TOLERANCE]
        if self._going_since is None:
            # Hand moved away again (e.g. Close hand, a preset): clear the old message.
            if off and self.info.text().startswith("At start pose"):
                self.info.setText("Not at the start pose.")
            return
        if not off:
            self.info.setText("At start pose. Ready for 'Close hand'.")
            self._going_since = None
        elif time.monotonic() - self._going_since > REACH_TIMEOUT:
            self.info.setText(
                "Did not reach the start pose: " + ", ".join(off) +
                ". Is the driver in ESTOP (press Enable), or is something blocking?")
            self._going_since = None
