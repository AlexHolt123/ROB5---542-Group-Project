# hand_driver

Actuator interface for the ROB5 tactile hand (the "Step 9B – Future Actuator
Interface" in the `TH_tactile_control` README). It is the **only** node that
talks to the 7 Dynamixel MX-64 motors.

The motor code in `hand_driver/legacy/` is copied from last semester's project,
[andersbloch09/RoboticHand](https://github.com/andersbloch09/RoboticHand)
(Apache-2.0), with only one import changed (marked `ROB5:`).

## What is new and what is from the old project

Every file starts with an `ORIGIN:` header. Inside mixed files, code based on
the old project is wrapped in `>>> FROM OLD PROJECT` / `<<< END FROM OLD PROJECT`.

| File | Origin |
|---|---|
| `hand_driver/legacy/*.py`, `legacy/DynamixelJSON/MX64.json` | **Copied from the old project, unchanged** except one import line in `controller.py` (marked `ROB5:`) |
| `hand_driver/hand_driver_node.py` | **New**, with marked blocks from the old project: motor IDs (`motor_config.py`), Finger/Thumb setup (`hand.py`), motor setup (`calibrator.py`), position formula (`motion.py`), shutdown (`main.py`) |
| `hand_driver/hand_layout.py` | **New**. Shared motor names (marked block from `motion_editor_gui.py`), finger order and grasp modes (mirror of our own `grasp_control_node.py`). Used by the driver, the simulator and `hand_ui` |
| `hand_driver/calibration.py` | **New.** Subclass of the old `Calibrator` that only closes to the limit and then returns slowly (the old "open until stall" step unwinds the tendon) |
| `hand_driver/motors.py` | **New**, with 2 marked blocks: torque constants and Nm→current formula (`motor_MX_64.py`) |
| `hand_driver/tactile_digit.py` | **New**. Uses the old 0 = open / 1 = closed convention, no copied code |
| `hand_driver/tactile_sim_node.py` | **New** |
| `config/hand_driver.yaml` | **New**. Port, baud, motor IDs and 0.25 Nm are old values (marked) |
| `test/`, `setup.py`, `setup.cfg`, `package.xml`, `README.md` | **New** |

## Nodes

| Executable | What it does |
|---|---|
| `hand_driver_node` | Drives the motors from `/tactile/actuator_command`. `sim:=true` runs without motors. |
| `tactile_sim_node` | Fake force/slip sensors for testing without the hand. Replaces `pico_serial_node` + `tactile_processing_node`. |

## Topics

| Topic | Type | Direction | Content |
|---|---|---|---|
| `/tactile/actuator_command` | `std_msgs/Float32MultiArray[5]` | in | −1…+1 per finger from `force_controller_node` |
| `/tactile/target_force` | `std_msgs/Float32MultiArray[5]` | in | > 0 means contact (from `grasp_control_node`) |
| `/tactile/grasp_mode` | `std_msgs/Int32` | in | 1 Cable Pinch (Thumb+Index), 2 Palm, 3 Fingertip (all) |
| `/hand/grasp_command` | `std_msgs/String` | in | `close`, `open`, `estop`, `enable` |
| `/hand/preshape` | `std_msgs/Float32MultiArray[7]` | in | Start position 0 (open) … 1 (closed) per motor |
| `/hand/joint_states` | `sensor_msgs/JointState` | out | 7 motors, position 0…1 |
| `/hand/finger_state` | `std_msgs/Int32MultiArray[5]` | out | 0 OPEN, 1 APPROACH, 2 FORCE, 3 RELEASE |
| `/hand/driver_status` | `std_msgs/String` (latched) | out | e.g. `READY (SIMULATION)`, `ESTOP ...` |

Finger order in all `[5]` arrays: Thumb, Index, Middle, Ring, Pinky.
Motor order in all `[7]` arrays: `finger_0` (Index), `finger_1` (Middle),
`finger_2` (Ring), `finger_3` (Pinky), `thumb_flexion`, `thumb_abduction`,
`index_abduction`.

## How a grasp works (per finger)

```
OPEN ──close──▶ APPROACH ──target_force>0──▶ FORCE ──open──▶ RELEASE ──▶ OPEN
                   ▲                           │
                   └──── contact lost 0.3 s ───┘
```

* **OPEN**: finger sits at its preshape.
* **APPROACH**: goal moves toward closed at `approach_speed` with the low
  `approach_torque_nm` current limit, until `grasp_control_node` reports contact.
* **FORCE**: goal moves by `actuator_command × force_speed` per second, current
  limit `force_torque_nm`. The goal never runs more than `max_goal_lead` ahead of
  the measured position (anti wind-up).
* **RELEASE**: straight back to preshape (only limited by `profile_velocity`, default no limit).

Only fingers in the active grasp mode close. The two abduction motors have no
force sensor and always follow the preshape.

## Run

```bash
# Simulation (no hand, no Pico):
ros2 run hand_driver hand_driver_node --ros-args -p sim:=true
ros2 run hand_driver tactile_sim_node
ros2 run TH_tactile_control grasp_control_node
ros2 run TH_tactile_control force_controller_node
ros2 topic pub --once /hand/grasp_command std_msgs/msg/String "{data: close}"

# Real motors:
sudo apt install ros-jazzy-dynamixel-sdk
ros2 run hand_driver hand_driver_node --ros-args \
  --params-file $(ros2 pkg prefix hand_driver)/share/hand_driver/config/hand_driver.yaml
```

On first start with real motors the calibration runs and saves
`~/.ros/hand_calibration.json`. **The hand must be fully open when it starts**:
each digit closes until it stalls (old calibration code) and then returns to
where it started, at the same `profile_velocity` as normal operation. Delete that file to recalibrate. If a digit stops
before it is fully closed, raise `calibration_torque_nm` (and/or
`calibration_timeout`) in `config/hand_driver.yaml`.

## Opening speed and tendons

`profile_velocity` / `profile_acceleration` (default 0 = no limit, like the old
project) limit the motor speed for big jumps: Open hand, calibration and
preview. Grasping is always gradual (`approach_speed`, `force_speed`). If the
tendons go slack and jump off the pulleys when the hand opens, set e.g.
`profile_velocity: 100` and `profile_acceleration: 20` in
`config/hand_driver.yaml` (and check the return springs).

## Known limitations

* **Baud rate**: the old project used 9600 baud. Each control cycle reads and
  writes all 7 motors one by one, which at 9600 baud takes far longer than
  50 ms, so the loop will run slower than `rate_hz` (a warning is logged).
  Changing the motor baud rate to 57600 or 1 000 000 in Dynamixel Wizard and
  setting `baud` accordingly fixes this.
* The grasp modes exist in two places: `hand_layout.GRASP_MODES` and
  `grasp_control_node.grasp_modes`. They must stay the same.
