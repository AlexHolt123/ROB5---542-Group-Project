# hand_ui

PyQt5 window for the ROB5 tactile hand. It is the old project's motion editor
([andersbloch09/RoboticHand](https://github.com/andersbloch09/RoboticHand),
Apache-2.0) running on ROS 2, plus two new tabs for tactile grasping.

The UI never talks to the motors. Everything goes through topics to
`hand_driver_node` and the `TH_tactile_control` nodes.

## What is new and what is from the old project

Every file starts with an `ORIGIN:` header. Code based on the old project is
wrapped in `>>> FROM OLD PROJECT` / `<<< END FROM OLD PROJECT`.

| File | Origin |
|---|---|
| `hand_ui/legacy/motion_editor_gui.py` | **Copied from the old project.** Changed: 2 import lines (marked `ROB5:`) |
| `hand_ui/legacy/motion_editor_lib.py` | **Copied from the old project.** Changed: library folder is `~/.ros/hand_ui/user_motions` (marked `ROB5:`) |
| `hand_ui/legacy/motion.py` | **Copied from the old project, unchanged** |
| `user_motions/*.json` | **Copied from the old project, unchanged** (9 grasp presets) |
| `hand_ui/legacy_adapters.py` | **New.** Subclasses of the old `MotionPlayer`, `KeyframeEditor` and `MotionEditorWindow` that only replace the methods that drove the motors |
| `hand_ui/ros_bridge.py` | **New.** The ROS node of the UI (runs in a background thread) |
| `hand_ui/grasp_tab.py` | **New.** Grasp tab |
| `hand_ui/sensor_tab.py` | **New.** Sensors tab (same idea as our `TH_sensor_input/Signal_Plotting.py`) |
| `hand_ui/hand_ui_node.py` | **New**, with one marked block based on the old `launch_motion_editor` |
| `test/`, `setup.py`, `setup.cfg`, `package.xml`, `README.md` | **New** |

## Tabs

| Tab | What it does | Origin |
|---|---|---|
| **Grasp** | Choose grasp mode, Close / Open / Emergency stop / Enable. Per finger: state, force, target force, error, command, slip lamp, position | New |
| **Preshape Editor** | The old keyframe editor. Sliders set the start pose of all 7 motors; *Preview on Gripper* sends it to the hand. Torque fields are hidden (tactile control decides the force). New *Send live* checkbox | Old, adapted |
| **Preshape Library** | The old motion library: save, load, delete, play | Old, unchanged |
| **Sensors** | Rolling 10 s plots of force + target force, slip magnitude and actuator command for all 5 fingers | New |

The buttons along the top (*Save / Play / Stop All Motion*, *Speed*, *Loop
Preview*) are the old window's and work on the Preshape Editor's keyframes.

**Preshape** = where the fingers stand before and after a grasp. When you
press *Close hand*, the fingers in the grasp mode start from their preshape,
close until contact, and then the tactile controller takes over. The two
abduction motors (no force sensors) always stay at their preshape.

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/hand/grasp_command` | `std_msgs/String` | out: `close`, `open`, `estop`, `enable` |
| `/hand/preshape` | `std_msgs/Float32MultiArray[7]` | out |
| `/tactile/grasp_mode` | `std_msgs/Int32` | out, repeated every second so late-starting nodes get it |
| `/sim/slip_event` | `std_msgs/Empty` | out, *Simulate slip* button |
| `/tactile/force`, `/tactile/slip_magnitude`, `/tactile/target_force`, `/tactile/slip_detected`, `/tactile/actuator_command`, `/tactile/force_error` | from `TH_sensor_input` / `TH_tactile_control` | in |
| `/hand/joint_states`, `/hand/finger_state`, `/hand/driver_status` | from `hand_driver_node` | in |

## Run

```bash
sudo apt install python3-pyqt5 python3-pyqtgraph   # once
ros2 run hand_ui hand_ui_node
# hide the "Simulate slip" box when using the real hand:
ros2 run hand_ui hand_ui_node --ros-args -p show_sim_tools:=false
```

On first start the 9 grasp presets from the old project are copied to
`~/.ros/hand_ui/user_motions/`. Your own saved presets go there too.

## Known limitations

* Torque values in old preset files are loaded and saved but not used.
* The old window still reads `calibration.json` from the current folder at
  startup (it is not needed any more; an empty result is fine).
