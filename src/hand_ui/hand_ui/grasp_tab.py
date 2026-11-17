# =============================================================================
# ORIGIN: NEW. Nothing from the old project.
#   The old UI had no live view of the grasp, because it had no sensors.
#   The Cable Pinch start pose box (pose_box.py) saves its pose with the old
#   project's MotionLibrary.
# =============================================================================
"""'Grasp' tab: choose grasp mode, close/open the hand, watch every finger."""

from PyQt5.QtCore import Qt
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QComboBox, QGridLayout, QGroupBox, QHBoxLayout, QLabel, QProgressBar,
    QPushButton, QVBoxLayout, QWidget,
)

from hand_driver.hand_layout import DIGITS, FINGER_NAMES, GRASP_MODES, TACTILE_DIGITS
from hand_driver.tactile_digit import STATE_NAMES
from hand_ui.pose_box import StartPoseBox

STATE_COLORS = {
    "OPEN": "#9e9e9e",
    "APPROACH": "#1e88e5",
    "FORCE": "#43a047",
    "RELEASE": "#fb8c00",
}
STALE_AFTER = 1.0  # seconds without data before a value is shown as stale

# Grasp modes that need an exact, saved start pose (shown only for these).
START_POSE_MODES = {1: "Cable Pinch"}


def _lamp(color):
    return (f"background:{color}; border-radius:9px; min-width:18px; "
            f"max-width:18px; min-height:18px; max-height:18px;")


class GraspTab(QWidget):

    def __init__(self, bridge, show_sim_tools=True):
        super().__init__()
        self.bridge = bridge
        layout = QVBoxLayout(self)

        # Status line --------------------------------------------------------
        self.status_label = QLabel()
        self.status_label.setStyleSheet("font-weight:bold; padding:4px;")
        layout.addWidget(self.status_label)

        # Controls -----------------------------------------------------------
        controls = QGroupBox("Grasp")
        row = QHBoxLayout(controls)
        row.addWidget(QLabel("Grasp mode:"))
        self.mode_combo = QComboBox()
        for mode, info in GRASP_MODES.items():
            fingers = ", ".join(FINGER_NAMES[i] for i in info["active_fingers"])
            self.mode_combo.addItem(f"{mode}: {info['name']}  ({fingers})", mode)
        self.mode_combo.currentIndexChanged.connect(self._on_mode)
        row.addWidget(self.mode_combo, 1)

        self.close_btn = QPushButton("Close hand")
        self.close_btn.clicked.connect(self._on_close)
        self.open_btn = QPushButton("Open hand")
        self.open_btn.clicked.connect(self._on_open)
        self.enable_btn = QPushButton("Enable")
        self.enable_btn.setToolTip("Turn the motors back on after an emergency stop")
        self.enable_btn.clicked.connect(lambda: bridge.publish_grasp_command("enable"))
        self.estop_btn = QPushButton("EMERGENCY STOP")
        self.estop_btn.setStyleSheet(
            "background:#d32f2f; color:white; font-weight:bold; padding:8px 16px;")
        self.estop_btn.clicked.connect(self._on_estop)
        for button in (self.close_btn, self.open_btn, self.enable_btn):
            button.setMinimumHeight(36)
            row.addWidget(button)
        row.addWidget(self.estop_btn)
        layout.addWidget(controls)

        # Saved start pose (only for the modes in START_POSE_MODES) ------------
        self.pose_boxes = {
            mode: StartPoseBox(bridge, preset_name)
            for mode, preset_name in START_POSE_MODES.items()
        }
        for box in self.pose_boxes.values():
            layout.addWidget(box)
        self._show_pose_box(self.mode_combo.currentData())

        # Per-finger table ---------------------------------------------------
        table = QGroupBox("Fingers")
        grid = QGridLayout(table)
        headers = ["Finger", "In grasp", "State", "Force [N]", "Target [N]",
                   "Error [N]", "Command [-1..1]", "Slip", "Position"]
        bold = QFont()
        bold.setBold(True)
        for col, text in enumerate(headers):
            header = QLabel(text)
            header.setFont(bold)
            grid.addWidget(header, 0, col)

        self.rows = []
        for i, name in enumerate(FINGER_NAMES):
            cells = {
                "in_grasp": QLabel(),
                "state": QLabel(),
                "force": QLabel(),
                "target": QLabel(),
                "error": QLabel(),
                "command": QLabel(),
                "slip": QLabel(),
                "position": QProgressBar(),
            }
            cells["position"].setRange(0, 100)
            cells["position"].setFormat("%v %")
            grid.addWidget(QLabel(name), i + 1, 0)
            for col, key in enumerate(["in_grasp", "state", "force", "target", "error",
                                       "command", "slip", "position"], start=1):
                widget = cells[key]
                if isinstance(widget, QLabel):
                    widget.setAlignment(Qt.AlignCenter)
                grid.addWidget(widget, i + 1, col)
            self.rows.append(cells)
        layout.addWidget(table)

        help_text = QLabel(
            "Close hand: the fingers in the selected mode close slowly until "
            "grasp_control_node detects contact, then force_controller_node takes "
            "over. Cable Pinch: Close hand first moves to the saved start pose, "
            "waits 2 s and then closes, so the grasp starts from the same pose "
            "every time. Other modes: set the start pose in the Preshape tabs.")
        help_text.setWordWrap(True)
        help_text.setStyleSheet("color:#666;")
        layout.addWidget(help_text)

        # Simulation helpers -------------------------------------------------
        if show_sim_tools:
            sim = QGroupBox("Simulation (only works with tactile_sim_node)")
            sim_row = QHBoxLayout(sim)
            slip_btn = QPushButton("Simulate slip")
            slip_btn.clicked.connect(bridge.publish_slip_event)
            sim_row.addWidget(slip_btn)
            sim_row.addStretch(1)
            layout.addWidget(sim)

        layout.addStretch(1)

    # Buttons. For the modes in START_POSE_MODES, Close hand first goes to the
    # saved start pose, waits, and then closes (StartPoseBox.close_from_start_pose).

    def _on_close(self):
        box = self.pose_boxes.get(self.mode_combo.currentData())
        if box is not None:
            box.close_from_start_pose()
        else:
            self.bridge.publish_grasp_command("close")

    def _cancel_sequences(self, reason):
        for box in self.pose_boxes.values():
            box.cancel(reason)

    def _on_open(self):
        self._cancel_sequences("Cancelled by Open hand.")
        self.bridge.publish_grasp_command("open")

    def _on_estop(self):
        self._cancel_sequences("Cancelled by EMERGENCY STOP.")
        self.bridge.publish_grasp_command("estop")

    def _on_mode(self, _index):
        mode = self.mode_combo.currentData()
        self._cancel_sequences("Cancelled: grasp mode changed.")
        self.bridge.publish_grasp_mode(mode)
        self._show_pose_box(mode)

    def _show_pose_box(self, mode):
        for box_mode, box in self.pose_boxes.items():
            box.setVisible(box_mode == mode)

    def refresh(self, snap):
        """Called by the main window timer with RosBridge.snapshot()."""
        status = snap["status"]
        if snap["joints_age"] is None or snap["joints_age"] > STALE_AFTER:
            status = "hand_driver_node is not running (no /hand/joint_states)"
        color = "#d32f2f" if ("ESTOP" in status or "ERROR" in status
                              or "not running" in status) else "#2e7d32"
        self.status_label.setText(f"Driver: {status}")
        self.status_label.setStyleSheet(f"font-weight:bold; padding:4px; color:{color};")

        latest, age = snap["latest"], snap["age"]
        active = GRASP_MODES[snap["grasp_mode"]]["active_fingers"]
        joints = dict(zip(DIGITS, snap["joints"]))
        joints_fresh = snap["joints_age"] is not None and snap["joints_age"] <= STALE_AFTER
        for box in self.pose_boxes.values():
            box.update_measured(snap["joints"], joints_fresh)

        def value(key, i, fmt="{:.2f}"):
            if age[key] is None or age[key] > STALE_AFTER:
                return "-"
            return fmt.format(latest[key][i])

        for i, cells in enumerate(self.rows):
            cells["in_grasp"].setText("yes" if i in active else "no")

            state = STATE_NAMES.get(int(latest["state"][i]), "?")
            if age["state"] is None or age["state"] > STALE_AFTER:
                state = "-"
            cells["state"].setText(state)
            cells["state"].setStyleSheet(
                f"color:white; background:{STATE_COLORS.get(state, '#bdbdbd')}; "
                f"border-radius:4px; padding:2px;")

            cells["force"].setText(value("force", i))
            cells["target"].setText(value("target", i))
            cells["error"].setText(value("error", i, "{:+.2f}"))
            cells["command"].setText(value("command", i, "{:+.2f}"))

            fresh = age["slip_detected"] is not None and age["slip_detected"] <= STALE_AFTER
            slipping = fresh and bool(latest["slip_detected"][i])
            cells["slip"].setStyleSheet(_lamp("#e53935" if slipping else "#c8e6c9"))
            cells["slip"].setToolTip(f"slip magnitude: {value('slip', i, '{:.1f}')}")

            cells["position"].setValue(int(round(joints[TACTILE_DIGITS[i]] * 100)))
