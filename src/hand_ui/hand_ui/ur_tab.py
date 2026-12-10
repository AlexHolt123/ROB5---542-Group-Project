"""UR saved-position control through ROS 2."""

import ipaddress
import math

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QComboBox, QFormLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit,
    QListWidget, QPushButton, QDoubleSpinBox, QScrollArea, QSlider, QInputDialog,
    QVBoxLayout, QWidget,
)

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

MOVE_STYLE = """
    QPushButton {
        background-color: #43a047;
        color: white;
        font-weight: bold;
        min-height: 42px;
    }
    QPushButton:hover {
        background-color: #2e7d32;
    }
    QPushButton:pressed {
        background-color: #1b5e20;
    }
"""


class UrTab(QWidget):
    """Saved-position controls with TCP poses and joint angles."""

    CARTESIAN_AXES = ("X", "Y", "Z", "Rx", "Ry", "Rz")
    JOINT_AXES = ("J1", "J2", "J3", "J4", "J5", "J6")

    def __init__(self, bridge):
        super().__init__()
        self.bridge = bridge
        self._positions = {}
        self._last_result = None
        self._disconnect_pending = False
        outer_layout = QVBoxLayout(self)
        scroll_area = QScrollArea()
        scroll_area.setWidgetResizable(True)
        content = QWidget()
        layout = QVBoxLayout(content)
        scroll_area.setWidget(content)
        outer_layout.addWidget(scroll_area)

        self.status_label = QLabel(
            "Waiting for robot connection.")
        self.status_label.setStyleSheet("color:#b26a00; font-weight:bold;")
        layout.addWidget(self.status_label)
        self.connection_status = QLabel("NOT_READY")
        layout.addWidget(self.connection_status)

        connection = QGroupBox("Robot connection")
        connection_layout = QHBoxLayout(connection)
        connection_layout.addWidget(QLabel("Robot IP:"))
        self.robot_ip_edit = QLineEdit("")
        self.robot_ip_edit.setPlaceholderText("e.g. 192.168.56.101")
        self.robot_ip_edit.setMaximumWidth(180)
        connection_layout.addWidget(self.robot_ip_edit)
        self.connect_button = QPushButton("Connect")
        self.connect_button.clicked.connect(self._set_robot_ip)
        connection_layout.addWidget(self.connect_button)
        self.disconnect_button = QPushButton("Disconnect")
        self.disconnect_button.clicked.connect(self._disconnect_robot)
        connection_layout.addWidget(self.disconnect_button)
        connection_layout.addStretch(1)
        layout.addWidget(connection)

        self.resume_button = QPushButton("Resume control")
        self.resume_button.clicked.connect(self._resume_control)
        self.resume_button.setEnabled(False)
        layout.addWidget(self.resume_button)

        stop_button = QPushButton("STOP ROBOT")
        stop_button.setStyleSheet(STOP_STYLE)
        stop_button.setToolTip("Software stop; not a safety-rated emergency stop")
        stop_button.clicked.connect(self._stop_robot)
        layout.addWidget(stop_button)

        motion_settings = QGroupBox("Global motion settings")
        settings_layout = QFormLayout(motion_settings)
        self.speed_slider = QSlider(Qt.Horizontal)
        self.speed_slider.setRange(1, 100)
        self.speed_slider.setValue(50)
        self.speed_value_label = QLabel("50%")
        self.speed_slider.valueChanged.connect(
            lambda value: self.speed_value_label.setText(f"{value}%"))
        speed_row = QHBoxLayout()
        speed_row.addWidget(self.speed_slider)
        speed_row.addWidget(self.speed_value_label)
        settings_layout.addRow("Speed override:", speed_row)

        self.acceleration_slider = QSlider(Qt.Horizontal)
        self.acceleration_slider.setRange(1, 100)
        self.acceleration_slider.setValue(50)
        self.acceleration_value_label = QLabel("50%")
        self.acceleration_slider.valueChanged.connect(
            lambda value: self.acceleration_value_label.setText(f"{value}%"))
        acceleration_row = QHBoxLayout()
        acceleration_row.addWidget(self.acceleration_slider)
        acceleration_row.addWidget(self.acceleration_value_label)
        settings_layout.addRow("Acceleration override:", acceleration_row)
        layout.addWidget(motion_settings)

        pose_group = QGroupBox("Current robot position")
        pose_form = QFormLayout(pose_group)
        self._pose_form = pose_form
        type_row = QHBoxLayout()
        type_row.addWidget(QLabel("Display coordinates:"))
        self.position_type_combo = QComboBox()
        self.position_type_combo.addItems(["Cartesian", "Joint"])
        self.position_type_combo.currentTextChanged.connect(self._update_pose_fields)
        type_row.addWidget(self.position_type_combo)
        type_row.addStretch(1)
        pose_form.addRow(type_row)
        self._fields = {}
        self._field_labels = {}
        for axis in self.CARTESIAN_AXES:
            field = QDoubleSpinBox()
            field.setRange(-10.0, 10.0)
            field.setDecimals(6)
            field.setReadOnly(True)
            field.setSingleStep(0.001)
            field.setSuffix(" m" if axis in ("X", "Y", "Z") else " rad")
            self._fields[axis] = field
            label = QLabel(f"{axis}:")
            self._field_labels[axis] = label
            pose_form.addRow(label, field)
        layout.addWidget(pose_group)

        saved_group = QGroupBox("Saved positions")
        saved_layout = QVBoxLayout(saved_group)
        name_row = QHBoxLayout()
        self.name_edit = QLineEdit()
        self.name_edit.setPlaceholderText("Position name")
        self.save_button = QPushButton("Save current")
        self.save_button.clicked.connect(self._save_position)
        name_row.addWidget(self.name_edit)
        name_row.addWidget(self.save_button)
        saved_layout.addLayout(name_row)

        self.position_list = QListWidget()
        saved_layout.addWidget(self.position_list)
        move_type_row = QHBoxLayout()
        move_type_row.addWidget(QLabel("Movement method:"))
        self.move_type_combo = QComboBox()
        self.move_type_combo.addItems(["Cartesian (moveL)", "Joint (moveJ)"])
        move_type_row.addWidget(self.move_type_combo)
        move_type_row.addStretch(1)
        saved_layout.addLayout(move_type_row)
        button_row = QHBoxLayout()
        delete_button = QPushButton("Delete")
        delete_button.clicked.connect(self._delete_position)
        self.move_button = QPushButton("MOVE TO SELECTED POSITION")
        self.move_button.setStyleSheet(MOVE_STYLE)
        self.move_button.setMinimumWidth(240)
        self.move_button.clicked.connect(self._move_to_position)
        rename_button = QPushButton("Rename")
        rename_button.clicked.connect(self._rename_position)
        button_row.addWidget(self.move_button)
        button_row.addWidget(rename_button)
        button_row.addWidget(delete_button)
        saved_layout.addLayout(button_row)
        layout.addWidget(saved_group)
        layout.addStretch(1)
        self.save_button.setEnabled(False)
        self.move_button.setEnabled(False)

    def _update_pose_fields(self, position_type):
        axes = self.CARTESIAN_AXES if position_type == "Cartesian" else self.JOINT_AXES
        for axis in tuple(self._fields):
            visible = axis in axes
            self._fields[axis].setVisible(visible)
            self._field_labels[axis].setVisible(visible)
        for axis in axes:
            if axis not in self._fields:
                field = QDoubleSpinBox()
                field.setRange(-6.283185, 6.283185)
                field.setDecimals(6)
                field.setReadOnly(True)
                field.setSingleStep(0.001)
                field.setSuffix(" rad")
                self._fields[axis] = field
                label = QLabel(f"{axis}:")
                self._field_labels[axis] = label
                self._pose_form.addRow(label, field)
            self._fields[axis].setVisible(True)
            self._field_labels[axis].setVisible(True)
        self.status_label.setText(
            f"{position_type} position fields selected.")

    def _resume_control(self):
        status, age = self.bridge.snapshot()["ur"].get("status", ("NOT_READY", float("inf")))
        if status != "TEACHING" or age >= 1 or self._disconnect_pending:
            return
        self.bridge.publish_ur_resume()
        self.status_label.setText("Resume control requested.")

    def _stop_robot(self):
        self.bridge.publish_ur_stop()
        self.status_label.setText("Stop requested.")

    def _disconnect_robot(self):
        self._disconnect_pending = True
        self.save_button.setEnabled(False)
        self.move_button.setEnabled(False)
        self.bridge.publish_ur_disconnect()
        self.status_label.setText("Disconnect requested.")

    def _set_robot_ip(self):
        robot_ip = self.robot_ip_edit.text().strip()
        try:
            ipaddress.ip_address(robot_ip)
        except ValueError:
            self.status_label.setText(
                f"'{robot_ip}' is not a valid robot IP address.")
            return
        self._disconnect_pending = False
        self.bridge.publish_ur_ip(robot_ip)
        self.status_label.setText(f"Connection requested: {robot_ip}")

    def refresh(self, snapshot):
        ur = snapshot["ur"]
        status, age = ur.get("status", ("NOT_READY", float("inf")))
        fresh = age < 1
        if fresh and status == "DISCONNECTED":
            self._disconnect_pending = False
        self.connection_status.setText(status if fresh else "NO RECENT STATUS")
        self.connect_button.setEnabled(not fresh or status == "DISCONNECTED")
        self.disconnect_button.setEnabled(not fresh or status != "DISCONNECTED")
        ready = fresh and status == "READY" and not self._disconnect_pending
        self.resume_button.setEnabled(fresh and status == "TEACHING" and not self._disconnect_pending)
        self.move_button.setEnabled(ready and self.position_list.currentItem() is not None)
        kind = self.position_type_combo.currentText()
        axes = self.CARTESIAN_AXES if kind == "Cartesian" else self.JOINT_AXES
        values, age = ur.get("tcp" if kind == "Cartesian" else "joints", ([], float("inf")))
        pose_valid = age < 0.5 and len(values) == 6 and all(map(math.isfinite, values))
        self.save_button.setEnabled(fresh and status in ("READY", "TEACHING") and self._valid_pose(ur, "tcp") and self._valid_pose(ur, "joints") and not self._disconnect_pending)
        if fresh and status != "DISCONNECTED" and pose_valid:
            for axis, value in zip(axes, values):
                self._fields[axis].setValue(value)
        result = ur.get("result")
        if result and result[0] != self._last_result:
            self._last_result = result[0]
            self.status_label.setText(result[0])
            if result[0].startswith("Disconnect failed:"):
                self._disconnect_pending = False

    @staticmethod
    def _valid_pose(ur, key):
        values, age = ur.get(key, ([], float("inf")))
        return age < 0.5 and len(values) == 6 and all(map(math.isfinite, values))

    def _current_pose(self):
        ur = self.bridge.snapshot()["ur"]
        status, status_age = ur.get("status", ("NOT_READY", float("inf")))
        if (self._disconnect_pending or status not in ("READY", "TEACHING")
                or status_age >= 1 or not self._valid_pose(ur, "tcp")
                or not self._valid_pose(ur, "joints")):
            raise RuntimeError("No fresh TCP pose and joint positions available.")
        return {"tcp_pose": list(ur["tcp"][0]),
                "joint_positions": list(ur["joints"][0])}

    def _save_position(self):
        name = self.name_edit.text().strip()
        if not name:
            self.status_label.setText("Enter a name before saving the position.")
            return
        if name in self._positions:
            self.status_label.setText("A position with that name already exists.")
            return
        try:
            self._positions[name] = self._current_pose()
        except RuntimeError as error:
            self.status_label.setText(str(error))
            return
        if not self.position_list.findItems(name, Qt.MatchExactly):
            self.position_list.addItem(name)
        self.name_edit.clear()
        self.status_label.setText(f"Position '{name}' saved locally in the UI.")

    def _rename_position(self):
        item = self.position_list.currentItem()
        if item is None:
            self.status_label.setText("Select a position to rename.")
            return

        old_name = item.text()
        new_name, accepted = QInputDialog.getText(
            self, "Rename position", "New name:", text=old_name
        )
        if not accepted:
            return

        new_name = new_name.strip()
        if not new_name:
            self.status_label.setText("Position name cannot be empty.")
            return
        if new_name == old_name:
            return
        if new_name in self._positions:
            self.status_label.setText("A position with that name already exists.")
            return

        self._positions[new_name] = self._positions.pop(old_name)
        item.setText(new_name)
        self.status_label.setText(f"Position '{old_name}' renamed to '{new_name}'.")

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
        position = self._positions[name]
        selected_type = (
            "Cartesian" if self.move_type_combo.currentText().startswith("Cartesian")
            else "Joint"
        )
        status, age = self.bridge.snapshot()["ur"].get("status", ("NOT_READY", float("inf")))
        if self._disconnect_pending or status != "READY" or age >= 1:
            self.status_label.setText("Robot not ready.")
            return
        key = "tcp_pose" if selected_type == "Cartesian" else "joint_positions"
        self.bridge.publish_ur_move(selected_type, position[key],
                                    self.speed_slider.value()/100, self.acceleration_slider.value()/100)
        self.status_label.setText(f"Move to '{name}' requested.")
