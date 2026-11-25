# =============================================================================
# ORIGIN: NEW
#   Replaces the old project's main.py + launch_motion_editor(): instead of
#   opening the motors itself, the UI starts a ROS node and talks to
#   hand_driver_node. The marked block is based on the old launch_motion_editor.
# =============================================================================
"""Entry point: ros2 run hand_ui hand_ui_node"""

import os
import shutil
import signal
import sys

import rclpy
from ament_index_python.packages import get_package_share_directory
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication, QLabel

from hand_ui.grasp_tab import GraspTab
from hand_ui.legacy import motion_editor_lib
from hand_ui.legacy_adapters import HandProxy, RosMotionEditorWindow
from hand_ui.ros_bridge import RosBridge
from hand_ui.sensor_tab import SensorTab
from hand_ui.ur_tab import UrTab

REFRESH_HZ = 20


def seed_motion_library():
    """First run: copy the old project's grasp presets into the library folder."""
    target = motion_editor_lib.MOTIONS_DIR
    os.makedirs(target, exist_ok=True)
    if any(name.endswith(".json") for name in os.listdir(target)):
        return
    source = os.path.join(get_package_share_directory("hand_ui"), "user_motions")
    for name in os.listdir(source):
        shutil.copy(os.path.join(source, name), target)


def main(args=None):
    rclpy.init(args=args)
    bridge = RosBridge()
    show_sim_tools = bridge.declare_parameter("show_sim_tools", True).value
    bridge.start()
    seed_motion_library()

    # >>> FROM OLD PROJECT: motion_editor_gui.py, launch_motion_editor
    # Same structure: create the app, create the window with a hand, show it.
    # Changed: the "hand" is a HandProxy that talks ROS, and two tabs are added.
    app = QApplication(sys.argv)
    grasp_tab = GraspTab(bridge, show_sim_tools=show_sim_tools)
    sensor_tab = SensorTab(history_seconds=bridge.history_seconds)
    ur_tab = UrTab(bridge)
    window = RosMotionEditorWindow(
        HandProxy(bridge),
        front_tabs=[(grasp_tab, "Grasp"), (ur_tab, "UR Robot")],
        back_tabs=[(sensor_tab, "Sensors")],
    )
    window.show()
    # <<< END FROM OLD PROJECT

    status = QLabel()
    window.statusBar().addWidget(status)

    def refresh():
        snap = bridge.snapshot()
        grasp_tab.refresh(snap)
        sensor_tab.refresh(snap)
        ur_tab.refresh(snap)
        status.setText(f"Driver: {snap['status']}")

    timer = QTimer()
    timer.timeout.connect(refresh)
    timer.start(int(1000 / REFRESH_HZ))

    # Let Ctrl+C in the terminal close the window.
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    keep_alive = QTimer()
    keep_alive.timeout.connect(lambda: None)
    keep_alive.start(200)

    exit_code = app.exec_()
    bridge.stop()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
