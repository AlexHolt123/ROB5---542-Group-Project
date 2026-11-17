"""First UI tab for manual UR robot control.

The controls deliberately stop at the UI boundary for now.  The UR ROS node
and its Ethernet protocol are not implemented yet, so commands are shown in
the status line instead of being sent to a robot.
"""

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QFormLayout, QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit,
    QListWidget, QPushButton, QDoubleSpinBox, QVBoxLayout, QWidget,
)


class UrTab(QWidget):
    """Manual TCP controls and a local list of saved TCP poses."""

    AXES = ("X", "Y", "Z", "Rx", "Ry", "Rz")

    def __init__(self):
        super().__init__()
        self._positions = {}
        layout = QVBoxLayout(self)

        self.status_label = QLabel(
            "UI klar. UR Ethernet/ROS-forbindelsen er ikke tilkoblet endnu.")
        self.status_label.setStyleSheet("color:#b26a00; font-weight:bold;")
        layout.addWidget(self.status_label)

        movement = QGroupBox("TCP Position")
        movement_grid = QGridLayout(movement)
        self._add_button(movement_grid, "X+", 0, 1, lambda: self._adjust("X", 1))
        self._add_button(movement_grid, "Y-", 1, 0, lambda: self._adjust("Y", -1))
        self._add_button(movement_grid, "Y+", 1, 2, lambda: self._adjust("Y", 1))
        self._add_button(movement_grid, "Z+", 2, 1, lambda: self._adjust("Z", 1))
        self._add_button(movement_grid, "X-", 3, 0, lambda: self._adjust("X", -1))
        self._add_button(movement_grid, "Z-", 3, 2, lambda: self._adjust("Z", -1))
        layout.addWidget(movement)

        orientation = QGroupBox("TCP Orientation")
        orientation_grid = QGridLayout(orientation)
        self._add_button(
            orientation_grid, "Rx-", 0, 0, lambda: self._adjust("Rx", -1))
        self._add_button(
            orientation_grid, "Rx+", 0, 2, lambda: self._adjust("Rx", 1))
        self._add_button(
            orientation_grid, "Ry-", 1, 0, lambda: self._adjust("Ry", -1))
        self._add_button(
            orientation_grid, "Ry+", 1, 2, lambda: self._adjust("Ry", 1))
        self._add_button(
            orientation_grid, "Rz-", 2, 0, lambda: self._adjust("Rz", -1))
        self._add_button(
            orientation_grid, "Rz+", 2, 2, lambda: self._adjust("Rz", 1))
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

    def _add_button(self, grid, text, row, column, callback):
        button = QPushButton(text)
        button.setMinimumSize(90, 45)
        button.clicked.connect(callback)
        grid.addWidget(button, row, column)

    def _adjust(self, axis, direction):
        field = self._fields[axis]
        field.setValue(field.value() + direction * field.singleStep())
        self.status_label.setText(
            f"UI-kommando: {axis}{'+' if direction > 0 else '-'} "
            "(ikke sendt til robotten endnu).")

    def _current_pose(self):
        return {axis: field.value() for axis, field in self._fields.items()}

    def _save_position(self):
        name = self.name_edit.text().strip()
        if not name:
            self.status_label.setText("Angiv et navn før positionen gemmes.")
            return
        self._positions[name] = self._current_pose()
        if not self.position_list.findItems(name, Qt.MatchExactly):
            self.position_list.addItem(name)
        self.name_edit.clear()
        self.status_label.setText(f"Position '{name}' gemt lokalt i UI'et.")

    def _delete_position(self):
        item = self.position_list.currentItem()
        if item is None:
            self.status_label.setText("Vælg en position, der skal fjernes.")
            return
        name = item.text()
        del self._positions[name]
        self.position_list.takeItem(self.position_list.row(item))
        self.status_label.setText(f"Position '{name}' fjernet.")

    def _move_to_position(self):
        item = self.position_list.currentItem()
        if item is None:
            self.status_label.setText("Vælg en position, der skal køres til.")
            return
        name = item.text()
        for axis, value in self._positions[name].items():
            self._fields[axis].setValue(value)
        self.status_label.setText(
            f"Kør til '{name}' er valgt; robotkommando mangler UR-backend.")
