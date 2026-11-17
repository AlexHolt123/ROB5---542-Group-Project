# =============================================================================
# ORIGIN: NEW
#   Small subclasses that let the old project's UI classes (in legacy/) run on
#   ROS 2 instead of driving the motors directly. Each class only overrides the
#   methods that touched the motors; everything else (the editor, keyframes,
#   save dialog, library, motion playback) is the old code unchanged.
# =============================================================================
"""ROS versions of the old MotionPlayer, KeyframeEditor and MotionEditorWindow."""

import contextlib
import io

from PyQt5.QtWidgets import QCheckBox, QLabel, QTabWidget

from hand_ui.legacy import motion_editor_gui as legacy_gui
from hand_ui.legacy.motion import MotionPlayer


class RosMotionPlayer(MotionPlayer):
    """The old MotionPlayer, but targets go to /hand/preshape.

    Kept from the old class: play_motion, play_sequence, stop_all,
    set_playback_speed and update (keyframe interpolation, easing, looping).
    Overridden: the four methods below, which used to write to the motors.
    """

    def _load_calibration(self):
        # The driver owns the calibration now; the UI only sends 0..1 values.
        return {}

    def _ensure_position_mode(self):
        # The driver sets the motor mode at startup.
        pass

    def _apply_torque_change(self, digit_name, torque_value):
        # Ignored on purpose: the current limits are set by the driver and the
        # tactile controller, not per keyframe. Old files still load fine.
        pass

    def _apply_targets(self, targets):
        if targets:
            self.hand.bridge.publish_preshape(targets)

    def update(self, dt):
        # The old Motion class prints a debug line on every update. Hide it so
        # the terminal stays readable (the old code itself is not changed).
        with contextlib.redirect_stdout(io.StringIO()):
            super().update(dt)


class HandProxy:
    """Stands in for the old Hand object that the old UI expects.

    The old MotionEditorWindow only uses hand.motion_player and hand.update().
    """

    def __init__(self, bridge):
        self.bridge = bridge
        self.motion_player = RosMotionPlayer(self)

    def update(self, dt):
        self.motion_player.update(dt)


class RosKeyframeEditor(legacy_gui.KeyframeEditor):
    """The old keyframe editor; 'Preview on Gripper' publishes /hand/preshape.

    Changed compared to the old editor:
      * The per-digit torque fields are hidden. With tactile control the
        driver and the force controller decide the current, not the preset.
        Torques in old files are still loaded and saved, just not used.
      * New 'Send live' checkbox: moving a slider moves the hand right away.
    """

    def init_ui(self):
        super().init_ui()
        for spinbox in self.torque_spinboxes.values():
            spinbox.hide()
        for label in self.findChildren(QLabel):
            if label.text() == "T:":
                label.hide()

        self.live_checkbox = QCheckBox("Send live (move the hand while dragging sliders)")
        self.layout().insertWidget(2, self.live_checkbox)

    def on_slider_changed(self, digit_name, value):
        super().on_slider_changed(digit_name, value)
        if getattr(self, "live_checkbox", None) and self.live_checkbox.isChecked():
            self.hand.bridge.publish_preshape({digit_name: value / 100.0})
            self.hand.bridge.publish_manual_preshape_override(digit_name)

    def preview_on_gripper(self):
        if self.current_keyframe_index < len(self.keyframes):
            positions = self.keyframes[self.current_keyframe_index][1]
            self.hand.bridge.publish_preshape(positions)
            if "thumb_flexion" in positions:
                self.hand.bridge.publish_manual_preshape_override("thumb_flexion")


class RosMotionEditorWindow(legacy_gui.MotionEditorWindow):
    """The old main window plus our new tabs.

    Changed compared to the old window:
      * Runs its update timer at 20 Hz instead of 5 Hz (smoother playback).
      * New tabs are added in front of / after the old ones.
      * Window title and a status bar with the driver status.
    """

    DT = 0.05

    def __init__(self, hand, front_tabs=(), back_tabs=()):
        # The old window builds a KeyframeEditor from its own module, so point
        # that name at our subclass before the old __init__ runs.
        legacy_gui.KeyframeEditor = RosKeyframeEditor
        super().__init__(hand)

        tabs = self.findChild(QTabWidget)
        tabs.setTabText(tabs.indexOf(self.keyframe_editor), "Preshape Editor")
        tabs.setTabText(1, "Preshape Library")
        for index, (widget, title) in enumerate(front_tabs):
            tabs.insertTab(index, widget, title)
        for widget, title in back_tabs:
            tabs.addTab(widget, title)
        tabs.setCurrentIndex(0)

        self.setWindowTitle("ROB5 Tactile Hand")
        self.resize(1150, 800)
