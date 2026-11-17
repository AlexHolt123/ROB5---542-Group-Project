"""First UI tab for manual UR robot control.

The controls deliberately stop at the UI boundary for now.  The UR ROS node
and its Ethernet protocol are not implemented yet, so commands are shown in
the status line instead of being sent to a robot.
"""

import ipaddress

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QFormLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit,
    QListWidget, QPushButton, QDoubleSpinBox, QVBoxLayout, QWidget,
)

ARROW_STYLE = """
    QPushButton {
        background-color: #79bdf0;
        border: none;
        color: white;
        font-size: 16px;
        font-weight: bold;
        min-width: 120px;
        min-height: 52px;
    }
    QPushButton:hover {
        background-color: #5daee8;
    }
    QPushButton:pressed {
        background-color: #3f96d4;
    }
"""

GROUP_STYLE = """
    QGroupBox {
        border: 4px solid #eeeeee;
        margin-top: 28px;
        padding: 8px;
    }
    QGroupBox::title {
        subcontrol-origin: margin;
        left: 0px;
        right: 0px;
        padding: 5px;
        background-color: #b7b5b7;
        color: #111111;
        font-size: 16px;
        font-weight: bold;
    }
"""

STOP_STYLE = """
    QPushButton {
        background-color: #d32f2f;
        color: white;
        font-weight: bold;
        min-height: 42px;
    }
    QPushButton:hover {
        background-color: #b71c1c;
    }
    QPushButton:pressed {
        background-color: #8f0000;
    }
"""


class UrTab(QWidget):
    """Manual TCP controls and a local list of saved TCP poses."""

    AXES = ("X", "Y", "Z", "Rx", "Ry", "Rz")

    def __init__(self):
        super().__init__()
        self._positions = {}
        layout = QVBoxLayout(self)

        self.status_label = QLabel(
            "UI ready. The UR Ethernet/ROS connection is not connected yet.")
        self.status_label.setStyleSheet("color:#b26a00; font-weight:bold;")
        layout.addWidget(self.status_label)

        connection = QGroupBox("Robot connection")
        connection_layout = QHBoxLayout(connection)
        connection_layout.addWidget(QLabel("Robot IP:"))
        self.robot_ip_edit = QLineEdit("192.168.0.2")
        self.robot_ip_edit.setPlaceholderText("e.g. 192.168.0.2")
        self.robot_ip_edit.setMaximumWidth(180)
        connection_layout.addWidget(self.robot_ip_edit)
        set_ip_button = QPushButton("Set robot IP")
        set_ip_button.clicked.connect(self._set_robot_ip)
        connection_layout.addWidget(set_ip_button)
        connection_layout.addStretch(1)
        layout.addWidget(connection)

        stop_button = QPushButton("STOP ROBOT")
        stop_button.setStyleSheet(STOP_STYLE)
        stop_button.setToolTip("Stop button visual placeholder")
        stop_button.clicked.connect(self._stop_robot)
        layout.addWidget(stop_button)

        movement = QGroupBox("TCP Position")
        movement.setStyleSheet(GROUP_STYLE)
        movement_layout = QHBoxLayout(movement)
        movement_columns = (
            (("Up", "X", 1), ("Down", "X", -1)),
            (("Forward", "Z", 1), ("Backward", "Z", -1)),
            (("Left", "Y", -1), ("Right", "Y", 1)),
        )
        for buttons in movement_columns:
            column = QVBoxLayout()
            for text, axis, direction in buttons:
                self._add_button(
                    column, text, lambda a=axis, d=direction: self._adjust(a, d))
            movement_layout.addLayout(column)
        layout.addWidget(movement)

        orientation = QGroupBox("TCP Orientation")
        orientation.setStyleSheet(GROUP_STYLE)
        orientation_layout = QHBoxLayout(orientation)
        orientation_columns = (
            (("Rotate left", "Rx", -1), ("Rotate right", "Rx", 1)),
            (("Tilt left", "Ry", -1), ("Tilt right", "Ry", 1)),
            (("Turn clockwise", "Rz", 1),
             ("Turn counterclockwise", "Rz", -1)),
        )
        for buttons in orientation_columns:
            column = QVBoxLayout()
            for text, axis, direction in buttons:
                self._add_button(
                    column, text, lambda a=axis, d=direction: self._adjust(a, d))
            orientation_layout.addLayout(column)
        layout.addWidget(orientation)

        pose_group = QGroupBox("TCP Pose")
        pose_form = QFormLayout(pose_group)
        self._fields = {}
        for axis in self.AXES:
            field = QDoubleSpinBox()
            field.setRange(-10000.0, 10000.0)
            field.setDecimals(3)
            field.setSingleStep(0.001)
            field.setSuffix(" mm" if axis in ("X", "Y", "Z") else " rad")
            self._fields[axis] = field
            pose_form.addRow(f"{axis}:", field)
        layout.addWidget(pose_group)

        saved_group = QGroupBox("Saved positions")
        saved_layout = QVBoxLayout(saved_group)
        name_row = QHBoxLayout()
        self.name_edit = QLineEdit()
        self.name_edit.setPlaceholderText("Position name")
        save_button = QPushButton("Save current")
        save_button.clicked.connect(self._save_position)
        name_row.addWidget(self.name_edit)
        name_row.addWidget(save_button)
        saved_layout.addLayout(name_row)

        self.position_list = QListWidget()
        saved_layout.addWidget(self.position_list)
        button_row = QHBoxLayout()
        delete_button = QPushButton("Delete")
        delete_button.clicked.connect(self._delete_position)
        move_button = QPushButton("Move to position")
        move_button.clicked.connect(self._move_to_position)
        button_row.addWidget(delete_button)
        button_row.addWidget(move_button)
        saved_layout.addLayout(button_row)
        layout.addWidget(saved_group)
        layout.addStretch(1)

    def _add_button(self, layout, text, callback):
        button = QPushButton(text)
        button.setStyleSheet(ARROW_STYLE)
        button.clicked.connect(callback)
        layout.addWidget(button)

    def _adjust(self, axis, direction):
        field = self._fields[axis]
        field.setValue(field.value() + direction * field.singleStep())
        self.status_label.setText(
            f"UI command: {axis}{'+' if direction > 0 else '-'} "
            "(not sent to the robot yet).")

    def _stop_robot(self):
        self.status_label.setText(
            "Stop button pressed. Robot control is not connected yet.")

    def _set_robot_ip(self):
        robot_ip = self.robot_ip_edit.text().strip()
        try:
            ipaddress.ip_address(robot_ip)
        except ValueError:
            self.status_label.setText(
                f"'{robot_ip}' is not a valid robot IP address.")
            return
        self.status_label.setText(
            f"Robot IP set to {robot_ip}. Connection is not implemented yet.")

    def _current_pose(self):
        return {axis: field.value() for axis, field in self._fields.items()}

    def _save_position(self):
        name = self.name_edit.text().strip()
        if not name:
            self.status_label.setText("Enter a name before saving the position.")
            return
        self._positions[name] = self._current_pose()
        if not self.position_list.findItems(name, Qt.MatchExactly):
            self.position_list.addItem(name)
        self.name_edit.clear()
        self.status_label.setText(f"Position '{name}' saved locally in the UI.")

    def _delete_position(self):
        item = self.position_list.currentItem()
        if item is None:
            self.status_label.setText("Select a position to delete.")
            return
        name = item.text()
        del self._positions[name]
        self.position_list.takeItem(self.position_list.row(item))
        self.status_label.setText(f"Position '{name}' deleted.")

    def _move_to_position(self):
        item = self.position_list.currentItem()
        if item is None:
            self.status_label.setText("Select a position to move to.")
            return
        name = item.text()
        for axis, value in self._positions[name].items():
            self._fields[axis].setValue(value)
        self.status_label.setText(
            f"Move to '{name}' selected; the UR backend is not implemented yet.")
