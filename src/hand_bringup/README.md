# hand_bringup

Starts the whole ROB5 tactile hand system with one command. Contains only a
launch file (`launch/hand.launch.py`), no nodes of its own. Everything in this
package is new (`ORIGIN: NEW`); the old project had no ROS.

## Usage

```bash
cd ~/Desktop/ROB5---542-Group-Project/ROB5---542-Group-Project
colcon build && source install/setup.bash

ros2 launch hand_bringup hand.launch.py                          # everything simulated
ros2 launch hand_bringup hand.launch.py sensors:=real            # real sensors, simulated motors
ros2 launch hand_bringup hand.launch.py sensors:=real motors:=real   # everything real
ros2 launch hand_bringup hand.launch.py ui:=false                # no window
ros2 launch hand_bringup hand.launch.py --show-args              # list the arguments
```

Stop everything with **Ctrl+C** in that terminal.

## Arguments

| Argument | Values | Default | Effect |
|---|---|---|---|
| `sensors` | `sim` / `real` | `sim` | `real`: `pico_serial_node` + `tactile_processing_node` (Pico on `/dev/ttyACM0`). `sim`: `tactile_sim_node` |
| `motors` | `sim` / `real` | `sim` | Sets `sim` on `hand_driver_node`. `real` needs the Dynamixel motors on `/dev/ttyUSB0` |
| `ui` | `true` / `false` | `true` | Starts `hand_ui_node` |
| `driver_params` | path | `hand_driver/config/hand_driver.yaml` | Parameter file for `hand_driver_node` (port, baud, motor IDs, speeds, current limits). `motors:=` always overrides `sim` in this file |

## What gets started

| Node | Package | When |
|---|---|---|
| `pico_serial_node` | TH_raspberry_pi | `sensors:=real` |
| `tactile_processing_node` | TH_sensor_input | `sensors:=real` |
| `tactile_sim_node` | hand_driver | `sensors:=sim` |
| `grasp_control_node` | TH_tactile_control | always |
| `force_controller_node` | TH_tactile_control | always |
| `hand_driver_node` | hand_driver | always (`sim` from `motors:=`) |
| `hand_ui_node` | hand_ui | `ui:=true` (the *Simulate slip* box is only shown with `sensors:=sim`) |

## Notes

* `tactile_processing_node` writes `logs/sensor_log.csv` in the folder you
  launch from (that is how `TH_sensor_input` works).
* If one node dies (e.g. the Pico is not plugged in), the others keep running.
  Look for `process has died` in the output.
