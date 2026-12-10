# RoboticHand
 This open-source robotic hand was designed and developed as part of a masters thesis in manufacturing technology and was further developed by this project group by changing the design to implement tactile sensors and incorporate them into the control algorithm. This was done as a fifth semester project in robotics at Aalborg University.

<img src="images/full hand.jpeg" width="425" height="859" />


 # Project Abstract
This project continues the work of Jensen, Jakobsen, and Lauridsen (https://github.com/andersbloch09/RoboticHand) with the goal of integrating tactile sensors and a new improved control system. This is done to tackle a prominent issue in many industries, such as car manufacturing, which is robotized cable manipulation and cable insertion. The project designs and manufactures a new robotic hand based on the hand of but optimizes it for cable manipulation and integration of tactile sensors. Furthermore, two different sensor types are mounted on the hand, PVDF film for slip detection through vibrations and FSR sensors for force sensing in the fingertips. The system architecture was changed to ROS2 to handle all the sensor data as well as communication with the actuators. The control system is a closed-loop proportional controller which acts on sensor feedback from the slip and force sensors. Control of the hand proved to work well but there were other issues during testing. The main issue was a lack of force in the hand due to the hand’s architecture. The force sensing also proved difficult due of the lack of force, as well as the FSR sensors need for a rigid backing. The final test revealed that the hand was reliably able to pinch the cable, and in 3/5 cases it was able to transport the cable to the insertion point but was never able to insert it into a USB port. The main areas for future improvements are mounting of sensors and wiring them as well as building a stronger body for the hand to endure more force.

## Grasping Images


<p align="center">
  <img src="images/hand pulling thin cable on load cell.jpg" height="250">
  <img src="images/Correctly%20pinched%20cable.jpg" height="250">
  <img src="images/hand%20inserting%20USB%20into%20port.jpg" height="250">
  <img src="images/strain%20gauge%20pinch.jpg" height="250">
</p>


## Setup

The system runs on Ubuntu with ROS2 Jazzy inside Docker, so ROS2 does not need to be installed on the computer. Docker Engine and Docker Compose must be installed:

```bash
sudo apt install docker.io docker-compose-v2
sudo usermod -aG docker $USER     # log out and in again afterwards
sudo usermod -aG dialout $USER    # access to the Pico and the U2D2
cd ROB5---542-Group-Project
chmod +x rob5.sh
```

**1. Motor IDs.** Identify the Dynamixel ID of each motor (e.g. with Dynamixel Wizard) and enter them under `motor_ids` in `src/hand_driver/config/hand_driver.yaml`. The baud rate of the motors must match `baud` in the same file (1 000 000 by default).

**2. Pico firmware.** Flash MicroPython on the Raspberry Pi Pico and copy `src/TH_raspberry_pi/TH_raspberry_pi/raspberry_pi_firmware/main.py` to it, see [Pico MicroPython Commands](#35-pico-micropython-commands). This only has to be done once.

**3. Connections.** Connect the motors to the PCB connector for motor power, connect the U2D2 (Dynamixel, `/dev/ttyUSB0`) and the Pico (sensors, `/dev/ttyACM0`) to the computer with USB.

**4. Power.** Turn on a lab power supply set to **12 V and 10 A**, and check that the LEDs on the motors light up. A lower current limit reduces the force the hand can apply.

**5. Calibration.** Place all digits in their most open position before starting the system. On the first start, each digit closes until it stalls and returns to the open position, and the result is saved in `~/.ros/hand_calibration.json`. If the file already exists, the calibration is skipped. To recalibrate, delete the file and start the system again:

```bash
rm ~/.ros/hand_calibration.json
./rob5.sh real
```

When the calibration is finished, the hand UI opens.

## How to use

When the setup above has been done, start the system from the repository root:

```bash
./rob5.sh real                 # real sensors and real motors
./rob5.sh sim                  # everything simulated, no hardware needed
./rob5.sh real motors:=sim     # real sensors, simulated motors
```

Stop the system with **Ctrl+C**.

## Dependencies
The code in this repository depends on the following packages:

![Python Version](https://img.shields.io/badge/Python-v.3.12.3%20-blue.svg)\
![Dynamixel SDK Version](https://img.shields.io/badge/Dynamixel_SDK-v.4.0.3%20-blue.svg)\
![PyQT5 Version](https://img.shields.io/badge/PyQT5-v.5.15.11%20-blue.svg)\

# Bill of Materials (BOM)
The following tables list the components and materials used for the robotic hand.

## 3D Print
| **Item** | **Part Number** | **Quantity** | **Unit Price** | **Link** |
|----|-----------|----|----|-----------------------|
| Finger Mount | Custom Design | 4 | n/a | n/a |
| First Link | Custom Design | 4 | n/a | n/a |
| Second Link | Custom Design | 5 | n/a | n/a |
| Fingertip | Custom Design | 3 | n/a | n/a |
| Index Fingertip | Custom Design | 1 | n/a | n/a |
| Thumb Fingertip | Custom Design | 1 | n/a | n/a |
| Thumb Mount | Custom Design | 1 | n/a | n/a |
| Large Joint Wheel | Custom Design | 5 | n/a | n/a |
| Small Joint Wheel | Custom Design | 4 | n/a | n/a |
| Palm | Custom Design | 1 | n/a | n/a |
| Palm Plate | Custom Design | 1 | n/a | n/a |
| Palm Body | Custom Design | 1 | n/a | n/a |
| Palm Attachment Point | Custom Design | 1 | n/a | n/a |
| Motor Tower Lid | Custom Design | 1 | n/a | n/a |
| Motor Tower | Custom Design | 1 | n/a | n/a |
| Motor Attachment Arm | Custom Design | 2 | n/a | n/a |
| Motor Tower Bottom | Custom Design | 1 | n/a | n/a |
| UR5 Attatchment Point | Custom Design | 1 | n/a | n/a |
| PCB Box | Custom Design | 1 | n/a | n/a |
| PCB Lid | Custom Design | 1 | n/a | n/a |
| Motor Pulley Wheel | Custom Design | 7 | n/a | n/a |

## Screws
| **Item** | **Part Number** | **Quantity** | **Unit Price** | **Link** |
|----|-----------|----|----|-----------------------|
| M3x30 CSK | n/a | n/a | n/a | n/a |
| M2x8 | n/a | n/a | n/a | n/a |
| M4x16 CSK | n/a | n/a | n/a | n/a |
| M3x25 CSK | n/a | n/a | n/a | n/a |
| M3x16 CSK | n/a | n/a | n/a | n/a |
| M2.5x10 CSK | n/a | n/a | n/a | n/a |
| M2x5 | n/a | n/a | n/a | n/a |
| M3x16 Set | n/a | n/a | n/a | n/a |
| M2x10 CSK | n/a | n/a | n/a | n/a |
| M3x10 CSK | n/a | n/a | n/a | n/a |

## Springs
| **Item** | **Part Number** | **Quantity** | **Unit Price** | **Link** |
|----|-----------|----|----|-----------------------|
| Extension Spring | 751-764 | 5 | 8.42 DKK | [RS Components](https://dk.rs-online.com/web/p/traekfjedre/0751764) |
| Extension Spring | 751-714 | 10 | 10.16 DKK | [RS Components](https://dk.rs-online.com/web/p/traekfjedre/0751714) |
| Extension Spring | 751-679 | 2 | 10.16 DKK | [RS Components](https://dk.rs-online.com/web/p/traekfjedre/0751679) |

## Threaded Heat Inserts
| **Item** | **Part Number** | **Quantity** | **Unit Price** | **Link** |
|----|-----------|----|----|-----------------------|
| Heat Inserts M2, M3, M4 | 590662 | 1 | 419.95 DKK | [3D Eksperten](https://3deksperten.dk/products/spider-threaded-heat-inserts-kit-500-pcs) |

## Sensors
| **Item** | **Part Number** | **Quantity** | **Unit Price** | **Link** |
|----|-----------|----|----|-----------------------|
| FSR 402 | 188-7119 | 4 | 125.58 DKK | [RS Components](https://dk.rs-online.com/web/p/sensor-udvikling/1887119?gb=a) |
| LDT0-028K | 2771930 | 5 | 45.221 DKK | [Farnell](https://dk.farnell.com/te-connectivity/ldt0-028k/piezoelectric-sensor-voltage/dp/2771930) |

## Motors and Power Supply
| **Item** | **Part Number** | **Quantity** | **Unit Price** | **Link** |
|----|-----------|----|----|-----------------------|
| Dynamixel MX-64 Motors | n/a | 7 | n/a | n/a |
| 4 Pin PCB Dynamixel | n/a | 1 | n/a | n/a |
| Dynamixel 4-pin RS-485 Cable | n/a | 7 | n/a | n/a |
| 12V 10A Power Supply | n/a | 1 | n/a | n/a |

## PCB
Main PCB:
| **Item** | **Part Number** | **Quantity** | **Unit Price** | **Link** |
|----|-----------|----|----|-----------------------|
| Raspberry Pi Pico | n/a | 1 | n/a | n/a |
| MCP3208 ADC | n/a | 2 | n/a | n/a |
| TLC271CP VBIAS | n/a | 1 | n/a | n/a |
| BAT54S Clamp Diodes | n/a | 6 | n/a | n/a |
| 2 Pole Screw Terminal 2.64 mm | n/a | 2 | n/a | n/a |
| 10 kΩ Resistor | n/a | 14 | n/a | n/a |
| 1 kΩ Resistor | n/a | 6 | n/a | n/a |
| 100 nF Capacitor | n/a | 9 | n/a | n/a |
| 4.7 nF Capacitor | n/a | 6 | n/a | n/a |
| 1 MΩ Resistor | n/a | 6 | n/a | n/a |
| 100 kΩ Resistor | n/a | 2 | n/a | n/a |
| 47Ω Resistor | n/a | 1 | n/a | n/a |
| 1 µF Capacitor | n/a | 1 | n/a | n/a |
| 10 µF Capacitor | n/a | 2 | n/a | n/a |

Finger Amplifier PCB:
| **Item** | **Part Number** | **Quantity** | **Unit Price** | **Link** |
|----|-----------|----|----|-----------------------|
| MCP6001T-I/OT Op-Amp | C116490 | 1 | n/a | n/a |
| 100 kΩ Resistor | C25741 | 2 | n/a | n/a |
| 10 MΩ Resistor | C26086 | 1 | n/a | n/a |
| 30 kΩ Resistor | C25776 | 1 | n/a | n/a |
| 10 kΩ Resistor | C25744 | 1 | n/a | n/a |
| 100 Ω Resistor | C25076 | 1 | n/a | n/a |
| 100 nF Capacitor | C1525 | 1 | n/a | n/a |
| 1 µF Capacitor | C52923 | 1 | n/a | n/a |
| 2-pin Header 2.00 mm | n/a | 1 | n/a | n/a |
| 4-pin Header 2.00 mm | n/a | 1 | n/a | n/a |

## Miscellaneous
| **Item** | **Part Number** | **Quantity** | **Unit Price** | **Link** |
|----|-----------|----|----|-----------------------|
| PTFE Tube 1.75 mm | 500498 | 2 | 90 DKK | [3D Eksperten](https://3deksperten.dk/products/ptfe-bowden-tube-1-75mm-60-cm?variant=43305804234972&utm_source=google&utm_medium=cpc&utm_campaign=3deksperten&bckpgc=CjwKCAjw88HWBhA3EiwAo2Zd6JAE-WS2pJtt_JYJVeuylqM4xTmPV0N-040wAWIbx7aV0hIEVTpmiBoCCS0QAvD_BwE&gad_source=1&gad_campaignid=19555005538&gbraid=0AAAAADs3mplZ_fI0kjX_xkv-rpaHpP3FM&gclid=CjwKCAjw88HWBhA3EiwAo2Zd6JAE-WS2pJtt_JYJVeuylqM4xTmPV0N-040wAWIbx7aV0hIEVTpmiBoCCS0QAvD_BwE) |
| MR52ZZ Ball Bearings 2x5x2.5 mm | B0F3XM6BMV | 2 | 102 | [Amazon](https://www.amazon.de/-/da/dobbeltstyrede-rillelejer-modelbygning-fr%C3%A6semaskiner-forskellige/dp/B0F3XM6BMV?th=1) |
| Braded Fishing Line Ø 0.35 mm | n/a | 1 | n/a | n/a |

# Contributors
This Repository, The Robotic Hand and Software Algorithm was designed and developed by Elias Hagedorn Hansen, William Bygballe Holm, Alexander Prosberg Holt and Olaf Grønastød in their Fifth Semester at Aalborg University.

<section id="sec_contributors">
<table>
  <tr> 
    <td align="center"><a target="_blank" rel="noreferrer noopener" href="https://github.com/Elias101002"><img src="https://avatars.githubusercontent.com/u/189353420?v=4" width="100px;" alt=""/><br/><sub><b>Elias Hagedorn Hansen</b></sub></a></br><a href="https://github.com/Elias101002" title=""></a></td>
    <td align="center"><a target="_blank" rel="noreferrer noopener" href="https://github.com/William-Bygholm"><img src="https://avatars.githubusercontent.com/u/187381045?v=4" width="100px;" alt=""/><br/><sub><b>Willaim Bygballe Holm</b></sub></a></br><a href="https://github.com/William-Bygholm" title=""></a></td>
    <td align="center"><a target="_blank" rel="noreferrer noopener" href="https://github.com/AlexHolt123"><img src="https://avatars.githubusercontent.com/u/189881897?v=4" width="100px;" alt=""/><br/><sub><b>Alexander Prosberg Holt</b></sub></a></br><a href="https://github.com/AlexHolt123" title=""></a></td>
    <td align="center"><a target="_blank" rel="noreferrer noopener" href="https://github.com/olafgronastod"><img src="https://avatars.githubusercontent.com/u/186817762?v=4" width="100px;" alt=""/><br/><sub><b>Olaf Grønastød</b></sub></a></br><a href="https://github.com/olafgronastod" title=""></a></td>
  </tr>
</table>






















































<!-- # Tactile Sensing And Adaptive Grasp Control System

This project implements a ROS2-based tactile sensing and adaptive grasp-control system for a robotic hand intended for cable manipulation and other deformable linear object (DLO) tasks.

The current prototype combines:

- 5 piezoelectric tactile sensors for slip and vibration detection
- 5 piezoresistive FSR sensors for contact and force measurement
- 2 × MCP3208 12-bit ADCs
- Raspberry Pi Pico H running MicroPython
- ROS2 Jazzy on Ubuntu Linux
- Piezoelectric band-pass and envelope processing
- Per-sensor startup noise-floor calibration
- FSR ADC-to-Newton calibration
- Contact and slip hysteresis
- Selectable grasp-mode slip-to-force coupling
- Adaptive target-force control
- Learned minimum gripping force
- Proportional force-error control
- Normalized actuator-command generation
- CSV logging
- Independent live plotting

The complete tactile acquisition and software control chain has been implemented and tested for all five fingers. The repository also contains a simulated tactile source, a seven-motor hand driver, a PyQt5 user interface and a combined ROS2 launch file.

Seven DYNAMIXEL MX-64 actuators have been selected for the robotic hand and a ROS2 driver interface is now present. The driver supports simulation and a real-motor path, but the hand still requires final mechanical integration, actuator verification and safety validation. The exact MX-64 communication variant, bus interface, actuator IDs, joint mapping and mechanical limits must be confirmed before real operation.

---

# 1. Current System Status

## Implemented And Tested

- 10 physical tactile sensors
- 5 piezoelectric channels
- 5 piezoresistive FSR channels
- Thumb-to-Pinky sensor mapping
- Dual MCP3208 acquisition
- Raspberry Pi Pico MicroPython firmware
- USB serial transport
- ROS2 Pico bridge
- Raw tactile publication
- Piezoelectric filtering
- Per-sensor idle-noise calibration
- Slip-magnitude generation
- FSR force conversion to Newtons
- Contact detection
- Slip hysteresis
- Three selectable grasp modes
- Grasp-level slip response within the selected mode
- Mode-dependent active-finger selection
- Grasp-state reset when changing mode
- Adaptive target-force increase and decrease
- Learned minimum gripping force per active force finger
- Five-finger force-error controller
- Output saturation and deadband
- Input watchdog
- CSV logging
- Separate live-plotting process
- End-to-end tactile processing at approximately 334 Hz
- Simulated tactile sensors for development without physical hardware
- Seven-motor simulated/real hand driver interface
- PyQt5 grasp, preshape and sensor user interface
- Combined `hand_bringup` launch file

## Current Grasp Modes

```text
1 = Cable Pinch
    Active fingers: Thumb + Index

2 = Can Palm Grasp
    Active fingers: Thumb + Index + Middle + Ring + Pinky
    Object is mechanically supported against the palm
    No palm tactile sensors are used

3 = Can Fingertip Grasp
    Active fingers: Thumb + Index + Middle + Ring + Pinky
    Object is held using the fingertips without palm contact
```

Modes 2 and 3 currently use the same tactile-force coupling. They remain separate because the actuator posture, joint targets, force limits or other parameters may differ once the physical hand is integrated.

## Pending Hardware Work

- Mechanically assemble the robotic hand
- Integrate 7 × DYNAMIXEL MX-64 actuators
- Identify exact MX-64 communication variant and protocol configuration
- Assign actuator IDs and actuator-to-joint mapping
- Determine mechanical joint limits and safe operating limits
- Validate the physical actuator interface
- Close the physical force-feedback loop on the assembled hand
- Tune the force controller with the real actuators
- Validate all three grasp modes on the physical hand
- Determine validated mechanical safety limits
- Perform final cable and can grasp experiments

---

# 2. System Architecture

The current architecture is:

```text
                  Tactile Hardware

      Piezoelectric Sensors       FSR Sensors
          Thumb-Pinky            Thumb-Pinky
               │                      │
               └──────────┬───────────┘
                          │
                  Signal Conditioning
                          │
                    2 × MCP3208
                          │
                         SPI
                          │
                  Raspberry Pi Pico
                          │
                     USB Serial
                          │
                          ▼
                 TH_raspberry_pi
                 pico_serial_node
                          │
                          ▼
                    /tactile/raw
                     10 values
                          │
                          ▼
                  TH_sensor_input
               tactile_processing_node
                          │
             ┌────────────┼────────────┐
             │            │            │
             ▼            ▼            ▼
      /tactile/force  /tactile/   CSV Logging
          5 values    slip_magnitude
                       5 values
             │            │
             └──────┬─────┘
                    │
                    │     /tactile/grasp_mode
                    │       Int32: 1, 2 or 3
                    │              │
                    └──────┬───────┘
                           ▼
                  TH_tactile_control
                  grasp_control_node
                           │
                           ▼
                /tactile/target_force
                       5 values
                           │
                           ▼
                  force_controller_node
                           │
                  ┌────────┴────────┐
                  ▼                 ▼
        /tactile/force_error   /tactile/actuator_command
              5 values                  5 values
                                            │
                                            ▼
                                  hand_driver_node
                                            │
                                            ▼
                                     7 × MX-64
                                            │
                                            ▼
                                      Robotic Hand
```

The five tactile force channels are intentionally kept separate from the seven
physical actuators. `hand_driver_node` translates the five flexion commands
into the current seven-motor hand layout while the two abduction motors follow
the preshape.

Live plotting is intentionally separated from the control-critical path:

```text
/tactile/raw
/tactile/slip_magnitude
/tactile/force
        │
        ▼
TH_sensor_input
 tactile_plotting_node
        │
        ▼
Matplotlib at approximately 10 Hz
```

This separation prevents plotting from reducing the tactile-processing frequency.

---

# 3. ROS2 Packages And Nodes

The project currently contains six primary ROS2 packages.

## TH_raspberry_pi

Responsible for communication between the Raspberry Pi Pico and ROS2.

Main node:

```text
pico_serial_node
```

Responsibilities:

- Open `/dev/ttyACM0`
- Read Pico serial packets
- Parse complete 10-sensor scans
- Check sequence numbers for packet loss
- Publish raw tactile ADC values

Published topic:

```text
/tactile/raw
```

## TH_sensor_input

Responsible for converting raw tactile measurements into physical force and processed slip information.

### tactile_processing_node

Responsibilities:

- Receive `/tactile/raw`
- Convert the 10-value array into named sensors
- Process the five piezoelectric channels
- Perform startup idle-noise calibration
- Convert FSR ADC values to Newtons
- Publish slip magnitude
- Publish measured force
- Write CSV logs

Subscribed topic:

```text
/tactile/raw
```

Published topics:

```text
/tactile/slip_magnitude
/tactile/force
```

### tactile_plotting_node

Responsibilities:

- Subscribe to the already processed tactile topics
- Store the most recent values
- Update Matplotlib at a human-readable rate
- Avoid blocking the tactile-processing callback

Subscribed topics:

```text
/tactile/raw
/tactile/slip_magnitude
/tactile/force
```

The plotting node is optional and is not required for control.

## hand_driver

The `hand_driver` package is the actuator layer between the five-channel
force controller and the seven physical DYNAMIXEL motors.

Current nodes:

```text
hand_driver_node
tactile_sim_node
```

`hand_driver_node` accepts `/tactile/actuator_command`, `/tactile/target_force`
and hand commands. With `sim:=true`, it runs without a motor bus and publishes
simulated joint states. With `sim:=false`, it uses the configured DYNAMIXEL
port, baud rate and motor IDs.

`tactile_sim_node` replaces the Pico bridge and tactile-processing node during
software-only testing. It derives force from simulated finger position and
publishes the same `/tactile/force` and `/tactile/slip_magnitude` topics as the
real tactile path.

The five tactile fingers are ordered:

```text
Thumb, Index, Middle, Ring, Pinky
```

The seven motor positions are ordered:

```text
finger_0, finger_1, finger_2, finger_3,
thumb_flexion, thumb_abduction, index_abduction
```

The two abduction motors follow the preshape because they have no corresponding
tactile force channel.

## hand_ui

The optional PyQt5 interface communicates through ROS2 topics rather than
opening the motors directly. It provides:

- Grasp mode selection
- Close, open, enable and emergency-stop commands
- Per-finger force, target-force, error, command and slip state
- Seven-motor preshape editing
- Preshape save/load/playback
- Live tactile plots
- A simulated-slip control when simulated sensors are active

The UI starts with:

```bash
ros2 run hand_ui hand_ui_node
ros2 launch TH_ur_control ur.launch.py
```

Use `show_sim_tools:=false` when connecting to real sensors:

```bash
ros2 run hand_ui hand_ui_node --ros-args -p show_sim_tools:=false
```

## hand_bringup

The `hand_bringup` package starts the complete system with one command. Its
launch arguments are:

| Argument | Values | Default | Effect |
|---|---|---|---|
| `sensors` | `sim` / `real` | `sim` | Simulated tactile node, or Pico bridge plus tactile processing |
| `motors` | `sim` / `real` | `sim` | Simulated driver, or DYNAMIXEL driver |
| `ui` | `true` / `false` | `true` | Start the PyQt5 interface |
| `driver_params` | YAML path | package config | Parameters for `hand_driver_node` |

Examples:

```bash
ros2 launch hand_bringup hand.launch.py
ros2 launch hand_bringup hand.launch.py sensors:=real
ros2 launch hand_bringup hand.launch.py sensors:=real motors:=real
ros2 launch hand_bringup hand.launch.py ui:=false
ros2 launch hand_bringup hand.launch.py --show-args
```

## TH_tactile_control

Responsible for grasp-mode selection, adaptive gripping-force generation and software force control.

Current nodes:

```text
grasp_control_node
force_controller_node
```

### grasp_control_node

Responsibilities:

- Receive the selected grasp mode
- Enable only the fingers belonging to the selected grasp
- Detect FSR contact using hysteresis
- Detect piezoelectric slip using hysteresis
- Convert active slip into a grasp-level slip event
- Increase target force for active fingers that currently have FSR contact
- Reduce target force after slip stops
- Learn a minimum stable gripping force independently for each active force finger
- Reset inactive fingers
- Reset the complete adaptive grasp state when the grasp mode changes
- Publish desired force for all five tactile force channels

Subscribed topics:

```text
/tactile/force
/tactile/slip_magnitude
/tactile/grasp_mode
```

Published topics:

```text
/tactile/slip_detected
/tactile/target_force
```

### force_controller_node

Responsibilities:

- Calculate force error
- Apply proportional force control
- Apply a force deadband
- Saturate the command to `[-1, +1]`
- Stop output when input data becomes stale
- Publish normalized commands for the hand actuator interface

Subscribed topics:

```text
/tactile/target_force
/tactile/force
```

Published topics:

```text
/tactile/force_error
/tactile/actuator_command
```

---

# 4. Sensor Configuration

The current robotic hand uses 10 tactile sensors.

There are no palm sensors in the current design.

| Raw Array Index | Sensor Name | Type | Finger |
|---:|---|---|---|
| 0 | `ElecThumb_0` | Piezoelectric | Thumb |
| 1 | `ElecIndex_1` | Piezoelectric | Index |
| 2 | `ElecMiddle_2` | Piezoelectric | Middle |
| 3 | `ElecRing_3` | Piezoelectric | Ring |
| 4 | `ElecPinky_4` | Piezoelectric | Pinky |
| 5 | `ResisThumb_5` | Piezoresistive | Thumb |
| 6 | `ResisIndex_6` | Piezoresistive | Index |
| 7 | `ResisMiddle_7` | Piezoresistive | Middle |
| 8 | `ResisRing_8` | Piezoresistive | Ring |
| 9 | `ResisPinky_9` | Piezoresistive | Pinky |

The mapping is stored in:

```text
TH_sensor_input/TH_sensor_input/Sensor_Config.py
```

For all processed five-finger topics, the fixed order is:

```text
0 Thumb
1 Index
2 Middle
3 Ring
4 Pinky
```

Index `0` is therefore the Thumb. There must be no old palm-specific conditions such as `i == 0` or `i > 0` in the five-finger controllers.

---

# 5. MCP3208 Channel Mapping

Both MCP3208 ADCs use the same physical finger mapping.

## Piezoelectric MCP3208

```text
CH0 -> unused
CH1 -> Thumb
CH2 -> Index
CH3 -> Middle
CH4 -> Ring
CH5 -> Pinky
CH6 -> unused
CH7 -> unused
```

## FSR MCP3208

```text
CH0 -> unused
CH1 -> Thumb
CH2 -> Index
CH3 -> Middle
CH4 -> Ring
CH5 -> Pinky
CH6 -> unused
CH7 -> unused
```

All 10 physical channels have been tested and verified.

---

# 6. Raspberry Pi Pico And MCP3208 Wiring

The project uses SPI0 on the Raspberry Pi Pico.

| Signal | Pico GPIO | Pico Physical Pin | MCP3208 Pin |
|---|---:|---:|---:|
| SCK | GP18 | 24 | 13 |
| MOSI | GP19 | 25 | 11 |
| MISO | GP16 | 21 | 12 |
| CS FSR | GP17 | 22 | 10 |
| CS Piezo | GP20 | 26 | 10 |

The ADCs share:

```text
SCK
MOSI
MISO
```

and use separate Chip Select signals:

```text
GP17 -> FSR MCP3208
GP20 -> Piezo MCP3208
```

The MCP3208 ADCs are powered and referenced using 3.3 V.

Example MicroPython SPI configuration:

```python
spi = SPI(
    0,
    baudrate=1_000_000,
    polarity=0,
    phase=0,
    sck=Pin(18),
    mosi=Pin(19),
    miso=Pin(16)
)

CS_FSR = Pin(17, Pin.OUT, value=1)
CS_PIEZO = Pin(20, Pin.OUT, value=1)
```

---

# 7. MCP3208 Read Function

The MCP3208 is a 12-bit ADC and therefore produces values from:

```text
0 ... 4095
```

The firmware uses a function of the following form:

```python
def read_mcp3208(channel, chip_select):
    if channel < 0 or channel > 7:
        raise ValueError("MCP3208 channel must be 0-7")

    tx = bytearray(3)
    rx = bytearray(3)

    tx[0] = 0x06 | (channel >> 2)
    tx[1] = (channel & 0x03) << 6
    tx[2] = 0x00

    chip_select.value(0)
    spi.write_readinto(tx, rx)
    chip_select.value(1)

    return ((rx[1] & 0x0F) << 8) | rx[2]
```

---

# 8. Pico Firmware And Sensor Scan

The Pico firmware is located at approximately:

```text
src/
└── TH_raspberry_pi/
    └── TH_raspberry_pi/
        └── raspberry_pi_firmware/
            └── main.py
```

The real-hardware scan reads CH1–CH5 from both ADCs.

```python
sensor_values = [
    read_mcp3208(1, CS_PIEZO),
    read_mcp3208(2, CS_PIEZO),
    read_mcp3208(3, CS_PIEZO),
    read_mcp3208(4, CS_PIEZO),
    read_mcp3208(5, CS_PIEZO),

    read_mcp3208(1, CS_FSR),
    read_mcp3208(2, CS_FSR),
    read_mcp3208(3, CS_FSR),
    read_mcp3208(4, CS_FSR),
    read_mcp3208(5, CS_FSR)
]
```

The returned order is therefore:

```text
Piezo Thumb
Piezo Index
Piezo Middle
Piezo Ring
Piezo Pinky
FSR Thumb
FSR Index
FSR Middle
FSR Ring
FSR Pinky
```

The firmware was originally configured around a 500 scans/s target. The measured ROS2 data rate of the current complete system is approximately 334 Hz, so the host-side signal-processing filters are now configured using the measured rate rather than assuming 500 Hz.

---

# 9. USB Serial Packet Format

The Pico sends one complete tactile scan per line.

Format:

```text
DATA,<sequence>,<sensor0>,<sensor1>,...,<sensor9>
```

The packet contains 12 comma-separated fields:

```text
DATA
+
sequence number
+
10 sensor values
```

The sensor order is:

```text
ElecThumb_0
ElecIndex_1
ElecMiddle_2
ElecRing_3
ElecPinky_4
ResisThumb_5
ResisIndex_6
ResisMiddle_7
ResisRing_8
ResisPinky_9
```

The sequence number allows `pico_serial_node` to detect missing packets.

Example:

```text
DATA,100,...
DATA,101,...
DATA,103,...
```

indicates that packet `102` was missed.

Only one program should access `/dev/ttyACM0` at a time.

---

# 10. Measured Data Rates

The actual rates were measured using:

```bash
ros2 topic hz /tactile/raw
ros2 topic hz /tactile/slip_magnitude
ros2 topic hz /tactile/force
```

Current measured behavior is approximately:

```text
/tactile/raw             ~334 Hz
/tactile/slip_magnitude  ~334 Hz
/tactile/force           ~334 Hz
```

These rates remain approximately 334 Hz with the independent plotting node running.

The signal-processing class is therefore currently configured with:

```python
sample_rate = 334.0
```

If the measured raw rate changes significantly, the configured processing sample rate should be updated because the digital filter coefficients depend on the actual update frequency.

---

# 11. Why Plotting Is A Separate Node

Originally, CSV logging and Matplotlib plotting were both executed synchronously inside `sensor_callback()`.

With plotting enabled, the observed rates were approximately:

```text
/tactile/raw             ~332 Hz
/tactile/slip_magnitude  ~5.7 Hz
```

The filters were designed using a much higher sample rate, so updating them at only approximately 5.7 Hz caused the slip envelope to decay extremely slowly.

A physical slip event could stop, while the software continued reporting slip for several seconds. During that time the adaptive controller continued increasing the target force toward the 6 N limit.

After removing plotting from the processing callback:

```text
/tactile/raw             ~334 Hz
/tactile/slip_magnitude  ~334 Hz
```

The solution was therefore to separate plotting into `tactile_plotting_node`.

The control-critical processing path remains fast while Matplotlib runs independently at approximately 10 Hz.

CSV logging remains in `tactile_processing_node` because testing showed that logging alone does not reduce the processed-topic rate from approximately 334 Hz.

---

# 12. Piezoelectric Signal Processing

The piezoelectric sensors are used to detect dynamic events such as:

- cable slip
- vibration
- rubbing
- contact motion
- transient mechanical events

The current signal-processing chain is:

```text
Raw Piezo ADC
      │
      ▼
10 Hz High-Pass Filter
      │
      ▼
80 Hz Low-Pass Filter
      │
      ▼
Absolute Value
      │
      ▼
6 Hz Envelope Low-Pass Filter
      │
      ▼
Per-Sensor Idle Baseline Subtraction
      │
      ▼
2-Unit Noise Deadband
      │
      ▼
Slip Magnitude
```

Current filter settings:

```text
Processing sample rate: 334 Hz
High-pass cutoff:         10 Hz
Low-pass cutoff:          80 Hz
Envelope cutoff:           6 Hz
```

Each piezoelectric sensor has independent filter state.

The high-pass filter removes DC offsets between physical channels, while the envelope produces a positive slip-related magnitude from the dynamic signal.

---

# 13. Per-Sensor Startup Noise Calibration

The five piezoelectric channels do not have identical idle noise levels.

Before baseline correction, stationary processed values could differ noticeably between fingers. This is undesirable because a single slip threshold should preferably describe dynamic motion above each sensor's own noise floor.

The processing system therefore performs a startup calibration for every piezoelectric sensor.

Current startup sequence:

```text
0.5 s filter warmup
       │
       ▼
2.0 s idle-envelope measurement
       │
       ▼
Calculate individual mean noise floor
       │
       ▼
Subtract noise floor from envelope
       │
       ▼
Apply 2-unit deadband
```

Total startup calibration time is approximately:

```text
2.5 s
```

The sensors should remain untouched during this period.

During warmup and calibration, published slip magnitude is held at zero so startup transients cannot trigger the grasp controller.

For each piezo sensor:

```text
corrected_slip = max(0, envelope - noise_floor)
```

Then:

```text
if corrected_slip < 2:
    corrected_slip = 0
```

This makes stationary output much closer to zero without introducing additional low-pass delay.

A typical startup terminal message is:

```text
ElecThumb_0 noise floor calibrated: ...
ElecIndex_1 noise floor calibrated: ...
ElecMiddle_2 noise floor calibrated: ...
ElecRing_3 noise floor calibrated: ...
ElecPinky_4 noise floor calibrated: ...
```

The calculated noise floors are specific to the current startup session.

---

# 14. Slip Detection Hysteresis

The grasp controller currently uses:

```text
Slip ON  = 30
Slip OFF = 15
```

Slip starts when:

```text
slip_magnitude >= 30
```

and remains active until:

```text
slip_magnitude <= 15
```

This hysteresis prevents repeated toggling around a single threshold.

The thresholds are currently retained from the prototype tests. Because per-sensor idle-baseline subtraction has now been added, the final threshold values should be revalidated experimentally with representative cable-slip events before final system validation.

The important requirement is that threshold tuning must be based on the corrected `/tactile/slip_magnitude`, not on raw ADC values.

---

# 15. FSR Signal Processing

The five FSR channels measure static contact force.

The processing chain is:

```text
Raw MCP3208 ADC
      │
      ▼
Piecewise Calibration Curve
      │
      ▼
Force [N]
      │
      ▼
/tactile/force
```

Therefore:

```text
/tactile/raw
```

contains raw ADC measurements, while:

```text
/tactile/force
```

contains force values in Newtons.

---

# 16. FSR Calibration

The calibration was performed using:

- the FSR sensor
- rubber glove/finger material
- the current 3D-printed force-transfer piece
- known masses

The current calibration table is:

| ADC | Force [N] |
|---:|---:|
| 0.0 | 0.000 |
| 817.0 | 1.246 |
| 1300.0 | 1.550 |
| 1887.4 | 1.766 |
| 2370.0 | 2.040 |
| 3140.0 | 3.041 |
| 3333.3 | 4.022 |
| 3535.0 | 4.983 |
| 3694.7 | 6.082 |
| 3713.3 | 7.043 |

Piecewise linear interpolation is used between the calibration points.

Values above the highest calibrated ADC point are clamped to the maximum calibrated force.

The FSR response becomes strongly nonlinear and compressed at higher forces. Above approximately 6 N, the useful force resolution is poor compared with the lower-force range.

The current software therefore limits adaptive target force to:

```text
6.0 N
```

This is a prototype control limit based primarily on the useful FSR measurement range. It is not yet a validated mechanical safety limit for the robotic hand.

---

# 17. FSR Creep And Validation

The FSRs exhibit creep under sustained load.

Calibration measurements were generally evaluated approximately 10 seconds after load application.

Example validation measurements:

```text
Known load:     approximately 180 g
Expected force: approximately 1.77 N
Measured:       approximately 1.75 N immediately
                approximately 1.92 N after 10 s
```

and:

```text
Known load:     approximately 310 g
Expected force: approximately 3.04 N
Measured:       approximately 2.95 N immediately
                approximately 3.00 N after 10 s
```

The current calibration was established using one sensor/mechanical configuration and is applied to all five FSR channels.

For final quantitative force validation, individual finger calibration should be considered because both sensor variation and finger mechanics can change the ADC-to-force relationship.

---

# 18. Contact Detection

Contact is detected independently for every FSR channel using hysteresis.

Current thresholds:

```text
Contact ON  = 0.80 N
Contact OFF = 0.40 N
```

A finger enters contact when:

```text
force >= 0.80 N
```

Once contact is active, it remains active until the force falls below the OFF threshold.

On new contact, the controller initializes:

```text
contact_reference_force = measured force
learned_min_force       = measured force
target_force            = measured force
```

On contact loss, that force finger resets:

```text
contact_detected
control_slip_active
searching_minimum
contact_reference_force
learned_min_force
target_force
```

If a finger is not part of the currently selected grasp mode, its force state is also reset and it is ignored by the adaptive controller.

---

# 19. Selectable Grasp Modes

The previous generic grasp-mode coupling has been replaced by three explicit grasp modes selected through:

```text
/tactile/grasp_mode
```

The topic uses:

```text
std_msgs/msg/Int32
```

Current modes:

| Mode | Name | Active Fingers | Intended Use |
|---:|---|---|---|
| 1 | Cable Pinch | Thumb, Index | Pick up or hold a cable between Thumb and Index |
| 2 | Can Palm Grasp | Thumb, Index, Middle, Ring, Pinky | Wrap all five fingers around a can while the can is supported against the palm |
| 3 | Can Fingertip Grasp | Thumb, Index, Middle, Ring, Pinky | Hold a can using the fingertips without palm contact |

There are intentionally no palm tactile sensors. In Mode 2, palm contact is a mechanical design feature rather than a measured tactile channel.

Mode 1 ignores Middle, Ring and Pinky tactile control inputs. Their adaptive force states are kept at zero.

Modes 2 and 3 use all five tactile fingers. They currently share the same tactile adaptation logic but are retained as separate modes so that later actuator poses, force limits or other parameters can differ.

The default startup mode is:

```text
1 = Cable Pinch
```

The future UI will publish the selected integer mode to `/tactile/grasp_mode`.

Until the UI is available, the mode can be changed manually:

```bash
ros2 topic pub --once /tactile/grasp_mode std_msgs/msg/Int32 "{data: 1}"
ros2 topic pub --once /tactile/grasp_mode std_msgs/msg/Int32 "{data: 2}"
ros2 topic pub --once /tactile/grasp_mode std_msgs/msg/Int32 "{data: 3}"
```

---

# 20. Slip State Versus Grasp-Level Force Control

Two different concepts are intentionally maintained.

## Per-Piezo Slip State

`/tactile/slip_detected` describes which active physical piezoelectric sensor currently detects slip.

Example:

```text
[0, 1, 0, 0, 0]
```

means the Index piezo sensor currently detects slip.

Piezo channels outside the selected grasp mode are ignored and reported inactive by the grasp controller.

## Grasp-Level Slip State

For the selected grasp mode, the controller evaluates whether any active piezo sensor currently reports slip.

Conceptually:

```text
grasp_slip = any(active slip sensor in selected grasp)
```

If `grasp_slip` is active, every finger that:

1. belongs to the selected grasp mode, and
2. currently has FSR contact

is allowed to increase its own target force.

### Mode 1 Example

```text
Cable Pinch
Active fingers: Thumb + Index

Thumb piezo detects slip
Index FSR has contact
Thumb FSR has no contact
```

Result:

```text
Index target increases
Thumb target remains 0
```

### Mode 2 Or 3 Example

```text
Ring piezo detects slip
Thumb, Index, Middle, Ring and Pinky all have FSR contact
```

Result:

```text
Thumb target  increases
Index target  increases
Middle target increases
Ring target   increases
Pinky target  increases
```

If only three of the five active fingers have FSR contact, only those three force targets increase.

---

# 21. Three-Pass Grasp Controller

The grasp-mode architecture is implemented using three logical passes.

## Pass 1 - Contact State

The controller determines the active-finger list from the selected grasp mode.

For all five force channels:

- active fingers use normal contact hysteresis
- inactive fingers are reset and ignored

This establishes which fingers are physically participating before slip is interpreted.

## Pass 2 - Piezo Slip State

Slip hysteresis is evaluated only for piezo sensors belonging to the selected grasp mode.

If none of the active FSR fingers has contact, active slip states are cleared. This prevents residual piezo vibration after object release from recreating target forces.

## Pass 3 - Force Adaptation

The controller creates one grasp-level slip state from the active piezo sensors.

For every active force finger with FSR contact:

- increase target force while grasp-level slip is active
- stop increasing when grasp-level slip clears
- wait for the release delay
- reduce target force toward that finger's learned minimum
- update that finger's learned minimum if slip returns during downward search

This separates:

```text
Which grasp is selected
```

from:

```text
Where slip is sensed
```

and from:

```text
Which fingers are actually carrying force
```

When the grasp mode changes, the complete adaptive grasp state is reset so learned values from one object or grasp cannot carry into another.

---

# 22. Adaptive Target-Force Controller

The adaptive grasp controller answers:

```text
"What force should each active finger attempt to apply?"
```

It does not directly command motor voltage, current, velocity or position.

Current parameters:

```text
Contact ON threshold:       0.80 N
Contact OFF threshold:      0.40 N

Slip ON threshold:          30
Slip OFF threshold:         15

Target force increment:     0.25 N
Target force decrement:     0.10 N
Learning margin:            0.10 N
Maximum target force:       6.00 N

Force increase cooldown:    0.50 s
Release delay:              1.00 s
Force decrease cooldown:    0.50 s
```

The general behavior is:

```text
FSR Contact
    │
    ▼
Initialize target force
    │
    ▼
Grasp-level slip?
    │
   YES
    │
    ▼
Increase target by 0.25 N
    │
    ▼
Repeat every 0.5 s while slip remains active
    │
    ▼
Slip clears
    │
    ▼
Wait 1.0 s
    │
    ▼
Reduce target by 0.10 N every 0.5 s
    │
    ▼
Stop at learned minimum
```

Target-force increases are based on the current target force, not on the instantaneous measured force.

---

# 23. Contact Reference Force

For every active force finger:

```text
contact_reference_force
```

stores the measured FSR force at initial contact.

It is useful as a record of the starting grasp condition but is not continuously updated as the target changes.

---

# 24. Learned Minimum Force

For every active force finger:

```text
learned_min_force
```

stores the current estimate of the lowest stable gripping force for that finger during the present grasp.

The learned minimum belongs to the FSR/force finger, not to the piezo sensor that detected slip.

Example during Mode 1:

```text
Index target is being reduced
Thumb piezo detects slip
Index FSR is active
Index target at slip = 1.60 N
Learning margin      = 0.10 N
```

Then the Index finger can learn:

```text
Index learned minimum = 1.70 N
```

The Thumb learned minimum is not changed unless the Thumb itself has active FSR contact and is also participating in the force adaptation.

The same rule applies to the five-finger can grasps: each contacting finger learns from its own target force even though the slip event is shared at grasp level.

The update is only performed when slip returns while that force finger is actively searching downward for the minimum stable force.

Random slip while the controller is not reducing does not automatically redefine the minimum.

On FSR contact loss, that finger's learned minimum is reset to zero. Changing grasp mode resets all learned minima and other adaptive grasp state.

---

# 25. Slip Release Response

A previous version of the system showed several seconds of apparent slip after physical slip had already stopped.

The root cause was not the adaptive grasp controller. It was the processing frequency being reduced to approximately 5.7 Hz by synchronous Matplotlib plotting.

After separating plotting from the processing node, the slip magnitude updates at approximately 334 Hz and the slip state clears quickly after physical motion stops.

This prevents unnecessary target-force increases toward the 6 N limit after a cable has already stabilized.

The corrected architecture therefore preserves the fast tactile processing path and avoids using additional heavy smoothing to hide the problem.

---

# 26. Force Controller

The software force controller answers:

```text
"What correction is required to move measured force toward target force?"
```

For each finger:

```text
force_error = target_force - measured_force
```

The current controller is proportional:

```text
command = Kp × force_error
```

Current gain:

```text
Kp = 0.40
```

The normalized command means:

```text
+1.0 = maximum correction toward increased grip force
 0.0 = hold / no correction
-1.0 = maximum correction toward reduced grip force
```

The result is saturated to:

```text
-1.0 ... +1.0
```

---

# 27. Force Deadband

Current force deadband:

```text
±0.05 N
```

If the absolute force error is inside this range, the controller publishes zero correction.

Example:

```text
Target   = 3.00 N
Measured = 2.98 N
Error    = +0.02 N
Command  = 0.00
```

The final deadband should be retuned after the physical actuator dynamics are known.

---

# 28. Force Controller Watchdog

The force controller contains a stale-data watchdog.

Current timeout:

```text
0.25 s
```

If target-force data or measured-force data becomes stale, the controller forces the actuator command to:

```text
0.0
```

This prevents continued output based on outdated tactile information.

Additional hardware-level safety behavior will be required when actuators are integrated.

---

# 29. Force Controller Validation

The following software behavior has been verified for all five fingers:

- five force-error values are published in the correct order
- five actuator commands are published in the correct order
- positive force error gives positive correction
- negative force error gives negative correction
- small errors inside the deadband produce zero correction
- commands are limited to `[-1, +1]`
- target-force changes from the adaptive grasp controller are followed
- learned-minimum changes are followed
- contact loss results in a zero target
- Thumb at array index 0 behaves like every other finger

Therefore:

```text
Step 9A - Software Force Controller
Status: Implemented And Tested
```

---

# 30. DYNAMIXEL Actuator Interface

The actuator hardware selected for the robotic hand is:

```text
7 × DYNAMIXEL MX-64
```

The actuators are available and the ROS2 `hand_driver` package now provides a
simulation path and a real-motor path. The hand is not yet fully mechanically
assembled or validated.

The next physical control layer will be:

```text
/tactile/actuator_command
          │
          ▼
  hand_driver_node
          │
          ├── Selected Grasp Mode
          ├── Joint / Actuator Mapping
          ├── Direction Mapping
          ├── Mechanical Limits
          └── Safety Limits
          │
          ▼
      DYNAMIXEL Bus
          │
          ▼
      7 × MX-64
          │
          ▼
      Robotic Hand
          │
          ▼
     Contact Force
          │
          ▼
          FSR
          │
          └──────── feedback
```

The current tactile controller publishes five normalized finger-force correction
values, while the hand contains seven actuators. `hand_driver_node` performs
the current mapping from five tactile force channels to the five flexion
motors. The two abduction motors follow the selected preshape.

Known actuator information:

- model family: DYNAMIXEL MX-64
- quantity: 7
- intended use: robotic-hand actuation

Still to be confirmed or validated during integration:

- exact MX-64 variant
- TTL or RS-485 communication interface
- DYNAMIXEL protocol / firmware version
- USB or controller interface used by the PC
- final actuator IDs
- final actuator-to-joint mapping
- opening/closing direction of each actuator
- joint zero positions
- mechanical position limits
- appropriate operating mode
- available actuator feedback used by the ROS2 layer
- safe position, torque/current and temperature limits
- startup and shutdown behavior
- emergency-stop behavior on the physical bus

The normalized command must not be used on an unsecured physical hand until
these properties and limits have been characterized.

---

# 31. ROS2 Topics

## /tactile/raw

Type:

```text
std_msgs/msg/Int32MultiArray
```

Values:

```text
10
```

Order:

```text
ElecThumb_0
ElecIndex_1
ElecMiddle_2
ElecRing_3
ElecPinky_4
ResisThumb_5
ResisIndex_6
ResisMiddle_7
ResisRing_8
ResisPinky_9
```

Units:

```text
Raw MCP3208 ADC counts
```

Observed rate:

```text
approximately 334 Hz
```

---

## /tactile/slip_magnitude

Type:

```text
std_msgs/msg/Float32MultiArray
```

Values:

```text
5
```

Order:

```text
Thumb
Index
Middle
Ring
Pinky
```

Contains baseline-corrected processed piezoelectric slip magnitude.

Observed rate:

```text
approximately 334 Hz
```

---

## /tactile/force

Type:

```text
std_msgs/msg/Float32MultiArray
```

Values:

```text
5
```

Order:

```text
Thumb
Index
Middle
Ring
Pinky
```

Units:

```text
Newtons
```

Observed rate:

```text
approximately 334 Hz
```

---

## /tactile/slip_detected

Type:

```text
std_msgs/msg/Int32MultiArray
```

Values:

```text
5
```

Order:

```text
Thumb
Index
Middle
Ring
Pinky
```

This topic represents the physical piezoelectric slip state of each finger.

Example:

```text
[0, 1, 0, 0, 0]
```

means the Index piezo sensor currently detects slip.

The grasp controller uses the active slip states to form a grasp-level slip event for the selected mode.

---

## /tactile/grasp_mode

Type:

```text
std_msgs/msg/Int32
```

Values:

```text
1 = Cable Pinch
2 = Can Palm Grasp
3 = Can Fingertip Grasp
```

The topic selects which fingers participate in tactile grasp control. Changing the mode resets the adaptive grasp state.

The future UI will publish this topic.

---

## /tactile/target_force

Type:

```text
std_msgs/msg/Float32MultiArray
```

Values:

```text
5
```

Units:

```text
Newtons
```

Order:

```text
Thumb
Index
Middle
Ring
Pinky
```

This is the desired force for every force finger after contact, slip and learned-minimum logic.

---

## /tactile/force_error

Type:

```text
std_msgs/msg/Float32MultiArray
```

Values:

```text
5
```

Units:

```text
Newtons
```

Definition:

```text
target_force - measured_force
```

---

## /tactile/actuator_command

Type:

```text
std_msgs/msg/Float32MultiArray
```

Values:

```text
5
```

Range:

```text
-1.0 ... +1.0
```

The topic is currently a software output and is not yet connected to physical actuators.

---

# 32. CSV Logging

CSV logging remains inside `tactile_processing_node`.

Current log location:

```text
logs/sensor_log.csv
```

The logger records information such as:

- elapsed time
- raw tactile values
- filtered piezoelectric values
- processed slip magnitude
- FSR ADC values
- processed force in Newtons

Testing confirmed that CSV logging alone does not reduce the tactile-processing output rate from approximately 334 Hz.

---

# 33. Live Plotting

Live plotting is handled by:

```text
tactile_plotting_node
```

rather than by `tactile_processing_node`.

The plotting process subscribes to the latest ROS2 sensor topics and updates the GUI at approximately:

```text
10 Hz
```

The plot rate is intentionally much lower than the tactile-processing rate.

This allows Matplotlib to be slow without slowing the control pipeline.

Typical displayed data includes:

```text
Raw Piezoelectric Signals
Processed Slip Magnitude
Raw Piezoresistive Signals
```

The control system must never depend on Matplotlib being open.

---

# 34. Development Environment

Current development environment:

```text
Ubuntu Linux
ROS2 Jazzy
Python 3
MicroPython on Raspberry Pi Pico H
```

Useful packages:

```bash
sudo apt install python3-serial
sudo apt install python3-pyqt5 python3-pyqtgraph
sudo apt install ros-jazzy-dynamixel-sdk
sudo apt install micropython-mpremote
```

If ROS2 is not available in the current shell:

```bash
source /opt/ros/jazzy/setup.bash
```

---

# 35. Pico MicroPython Commands

Check the Pico serial device:

```bash
ls /dev/ttyACM*
```

Temporarily run the local firmware:

```bash
mpremote connect /dev/ttyACM0 run \
src/TH_raspberry_pi/TH_raspberry_pi/raspberry_pi_firmware/main.py
```

Copy the firmware permanently to the Pico:

```bash
mpremote connect /dev/ttyACM0 fs cp \
src/TH_raspberry_pi/TH_raspberry_pi/raspberry_pi_firmware/main.py \
:main.py
```

Reset the Pico:

```bash
mpremote connect /dev/ttyACM0 reset
```

List files on the Pico:

```bash
mpremote connect /dev/ttyACM0 fs ls
```

Check which process is using the serial port:

```bash
fuser /dev/ttyACM0
```

Do not leave `mpremote` connected while `pico_serial_node` is running.

---

# 36. Building The ROS2 Workspace

From the repository root:

```bash
cd ~/Desktop/TactileHand/ROB5---542-Group-Project
```

Source ROS2:

```bash
source /opt/ros/jazzy/setup.bash
```

Build the workspace:

```bash
colcon build --symlink-install
```

Source the workspace:

```bash
source install/setup.bash
```

Build only the sensor-input package:

```bash
colcon build \
    --packages-select TH_sensor_input \
    --symlink-install
```

Build only the tactile-control package:

```bash
colcon build \
    --packages-select TH_tactile_control \
    --symlink-install
```

Generated ROS2 directories should not be committed:

```text
build/
install/
log/
```

---

# 37. Running The Current System

The recommended way to start the complete system is the combined launch file.
It starts the sensor source, tactile controller, hand driver and optional UI.

## Recommended: Running With Docker (Ubuntu Linux)

The Docker image includes ROS2 Jazzy, PyQt5, the Dynamixel SDK and `ur_rtde`.
These do not need to be installed on the host for the Docker workflow. Docker
Engine and the Docker Compose v2 plugin must already be installed. A graphical
X11 or XWayland session is required for the UI.

### Quick start: `rob5.sh`

Everything below can be done with one script in the repository root. It sources
`docker-env.sh` itself and always rebuilds the image before starting, so code
changes are never forgotten (only changed layers are rebuilt).

**One-time setup** (skip the steps that are already done):

```bash
sudo apt install docker.io docker-compose-v2   # Docker Engine + "docker compose"
sudo usermod -aG docker $USER                  # use Docker without sudo (log out and in again)
cd ~/Desktop/ROB5---542-Group-Project/ROB5---542-Group-Project
chmod +x rob5.sh
```

**Start the system** (terminal 1, from the repository root):

```bash
./rob5.sh sim                  # simulated sensors and motors (UI + UR control)
./rob5.sh real                 # real Pico sensors and real Dynamixel motors
./rob5.sh real motors:=sim     # real sensors, simulated motors
./rob5.sh real sensors:=sim    # simulated sensors, real motors
./rob5.sh sim ui:=false        # any other launch argument can be appended
```

Stop with **Ctrl+C** in the same terminal; that is enough, the next
`./rob5.sh sim|real` starts it again. If Ctrl+C does not stop it, press Ctrl+C
once more (Docker then forces the stop). `./rob5.sh down` is only needed if a
container is left running, for example after closing the terminal.

**Record a rosbag** (terminal 2, while the system runs):

```bash
./rob5.sh bag my_test                                # all topics -> ../bags/my_test
./rob5.sh bag my_test /tactile/raw /tactile/force    # only these topics
./rob5.sh bag my_test -a --include-hidden-topics     # also hidden topics (names starting with _)
```

Stop the recording with Ctrl+C. An existing bag name is refused, so old bags are
never overwritten. `-a` records all topics and services, but service calls are
only recorded from nodes that enable service introspection, which none of the
ROB5 nodes do; in practice all topics are recorded. All sensor and control data
is on topics.

**Other commands:**

```bash
./rob5.sh shell                # terminal inside the running container (ros2 is ready to use)
./rob5.sh down                 # stop and remove all ROB5 containers
```

Inside `./rob5.sh shell`, for example:

```bash
ros2 node list
ros2 topic list
ros2 topic echo /ur/status
ros2 topic echo /ur/command_result
python3 -c "import rtde_receive as r; print(r.RTDEReceiveInterface('192.168.1.201').getActualQ())"
exit
```

Because the container uses the host network, `ros2 topic echo ...` also works in
a normal host terminal when ROS 2 Jazzy is installed on the host.

**Shared with the native (non-Docker) setup:**

| What | Where on the host |
|---|---|
| Motor calibration `hand_calibration.json` | `~/.ros/` (the same file with and without Docker) |
| Saved poses, e.g. the Cable Pinch start pose | `~/.ros/hand_ui/user_motions/` |
| `sensor_log.csv` | `logs/` in the repository |
| Rosbags from `./rob5.sh bag` | `../bags/` next to the repository (set `ROB5_BAGS` to change) |

The container uses the host's inter-process memory (`ipc: host`), so
`ros2 bag record` and `ros2 topic echo` run directly on the host (native ROS 2
Jazzy) also receive the container's data.

### First-time setup and full simulation (manual Compose commands)

Open a terminal in the repository root (the directory containing `Dockerfile`
and `compose.yaml`):

```bash
docker --version
docker compose version
source docker-env.sh
docker compose build
docker compose up
```

The environment script sets the host UID/GID, Xauthority path, the shared
`~/.ros`, bag folder and serial group, and creates the shared directories as the
normal user. Source it in each new host terminal before running Compose
commands. The first build downloads dependencies and builds the ROS2 workspace.
Subsequent builds can reuse cached layers.

The default Compose service `rob5` starts the combined launch file with simulated
tactile sensors, simulated hand motors, the UI and UR control. No Raspberry Pi
Pico, tactile sensors, Dynamixel motors or physical UR5 are required. The UR
control node is started, but the robot connection is requested from the UI.

### Testing the UI with URSim

1. Start the UR5 CB3 URSim container separately using your existing URSim setup.
   URSim is not included in this project's Compose file. Ensure its IP address
   is reachable from the Linux host and the simulated robot is powered on and
   ready in PolyScope.
2. Start the ROB5 container using the simulation commands above.
3. In the UR tab, enter the actual URSim IP address (for example,
   `192.168.56.101` if that is the address assigned to your simulator).
4. Click **Connect** and check the robot status and live TCP/joint values.
5. Use PolyScope to place the simulated robot at two distinct, reachable poses
   and save each current position in the UI. Test Rename and Delete as needed.
6. Select a saved position and test MoveJ and MoveL separately at low speed.
   Check Stop and Disconnect, then reconnect. A software stop is not a
   safety-rated emergency stop.

This tests the UR interface and simulated hand software, not physical tactile
measurements or actuator performance. Host networking is used by the ROB5
container; it does not automatically make an unreachable URSim address reachable.

### Inspecting ROS2 inside the running container

Open another terminal in the repository root:

```bash
./rob5.sh shell
# or manually (docker exec skips the entrypoint, so ROS must be sourced):
source docker-env.sh
docker compose exec rob5 bash
source /opt/ros/jazzy/setup.bash
source /workspace/install/setup.bash
ros2 node list
ros2 topic list
python3 -c "import rtde_control, rtde_receive; print('RTDE OK')"
```

Run any of the following individually to inspect the UR interface:

```bash
ros2 topic echo /ur/robot_ip
ros2 topic echo /ur/status
ros2 topic echo /ur/tcp_pose
ros2 topic echo /ur/joint_positions
ros2 topic echo /ur/command_result
ros2 topic echo /ur/disconnect
```

Press Ctrl+C to stop an echo. An empty message (`{}`) on `/ur/disconnect`
is expected when the Disconnect button publishes. It does not itself confirm
that the robot has disconnected; check the status and command result.
Type `exit` to leave the container shell.

### Launch options and individual nodes

The combined launch file accepts `sensors:=sim|real`, `motors:=sim|real`,
`ui:=true|false`, `ur:=true|false`, and `driver_params:=<YAML path>`.
The default values are `sim`, `sim`, `true`, `true`, and the installed driver
configuration respectively.

For an alternative launch, first stop the normal service to avoid duplicate
nodes or competing robot connections. From the repository root:

```bash
source docker-env.sh
docker compose down
docker compose run --rm rob5 ros2 launch hand_bringup hand.launch.py ui:=false
```

To run only the UR control node instead:

```bash
docker compose run --rm rob5 ros2 launch TH_ur_control ur.launch.py
```

### Running with physical hand hardware

Only use the hardware override after verifying wiring, serial ports, motor IDs,
communication settings, mechanical limits and the physical emergency-stop
procedure. Keep the physical robot disconnected until its operation has been
validated separately.

```bash
./rob5.sh real
# or manually:
source docker-env.sh
docker compose -f compose.yaml -f compose.hardware.yaml up --build
```

The override mounts the host's `/dev` and allows only serial devices
(`ttyACM*` for the Pico, `ttyUSB*` for the Dynamixel bus), so the container
also starts when only one of them is plugged in, and a replugged device is
still reachable. It sets both sensors and motors to `real`. `docker-env.sh`
sets `SERIAL_GID` to the `dialout` group automatically. Do not touch the piezoelectric
sensors during initial idle-noise calibration. This override is not needed
for URSim testing.

### Updating code, logs and shutdown

Source files are copied into the image during build, not mounted live. After
editing Python code, launch files or dependencies, rebuild and restart.
`./rob5.sh sim|real` always rebuilds; manually:

```bash
source docker-env.sh
docker compose up --build
```

For a hardware session, use the same two Compose files as above when rebuilding
or shutting down. Inspect logs with `docker compose logs -f rob5`. The runtime
home is mounted under `docker-data/home/`; `~/.ros`, `logs/` and the bag folder
are shared with the host (see the table in *Quick start*).

Stop robot motion and disconnect from the UI before shutting down. Press Ctrl+C
in the foreground terminal. Ctrl+C alone is enough between runs; use
`./rob5.sh down` (or `docker compose -f compose.yaml -f compose.hardware.yaml down`)
only to clean up a container that is still running.

### Troubleshooting

- **Docker permission denied:** verify access to the Docker daemon according to
  your local Docker installation. Do not use `sudo colcon build` on the host.
- **Xauthority file not readable / Qt display error:** use a graphical desktop
  terminal, check `echo "$DISPLAY"` and `echo "$XAUTHORITY"`, and source
  `docker-env.sh` again. The script requires a readable Xauthority file. Do not
  disable X server access control globally.
- **UR connection fails / the UI stays at "Connection requested":** the most
  common cause is that the robot is not powered on (`Robotmode: POWER_OFF`).
  While `RTDEControl` waits, the UR control node is blocked, so restart the
  system (Ctrl+C, then `./rob5.sh real`) after fixing the robot. Check from the
  host (replace the IP with your robot's):

  ```bash
  ping -c 3 192.168.1.201
  nc -zv 192.168.1.201 30004    # RTDE
  nc -zv 192.168.1.201 30003    # script upload
  nc -zv 192.168.1.201 29999    # dashboard server
  for cmd in "robotmode" "safetystatus" "programState" "PolyscopeVersion"; do
    printf "$cmd\n" | nc -w 2 192.168.1.201 29999 | tail -n 1
  done
  ```

  Expected: `Robotmode: RUNNING`, `Safetystatus: NORMAL`, `STOPPED` (no other
  program, such as External Control, running). To power on the robot and release
  the brakes from the host (or press ON, then START on the PolyScope
  initialisation screen):

  ```bash
  printf "power on\n"      | nc -w 2 192.168.1.201 29999 | tail -n 1
  sleep 5
  printf "brake release\n" | nc -w 2 192.168.1.201 29999 | tail -n 1
  sleep 5
  printf "robotmode\n"     | nc -w 2 192.168.1.201 29999 | tail -n 1   # should be RUNNING
  ```

  If a port is refused, enable the service in PolyScope. On e-Series robots
  (PolyScope 5) the robot must also be in **Remote Control** mode; the lab's UR5
  is a CB3 (software 3.15), which has no such mode. To test `ur_rtde` directly:

  ```bash
  ./rob5.sh shell
  python3 -c "import rtde_receive as r; print(r.RTDEReceiveInterface('192.168.1.201').getActualQ())"
  python3 -c "import rtde_control as c; c.RTDEControlInterface('192.168.1.201'); print('control OK')"
  ```
- **Missing serial device:** `./rob5.sh real` prints a note for each device that
  is not plugged in; the node that needs it then reports the error.
- **Code changes not visible:** rebuild the image with `docker compose up --build`.

The Docker build and end-to-end URSim/hardware integration must be verified on
the target Linux computer; these instructions describe the intended setup.

## Native ROS2 Workflow (Without Docker)

The following commands require ROS2 and all node dependencies (including `ur_rtde` when UR control is enabled) to be installed locally and the workspace to be built.

## Full Simulation

```bash
cd ~/Desktop/TactileHand/ROB5---542-Group-Project
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch hand_bringup hand.launch.py
```

The default launch uses `tactile_sim_node`, simulated motors and the PyQt5 UI.
Press **Close hand** to begin a grasp and use **Simulate slip** to inject a
temporary slip event.

Run headless when no graphical display is available:

```bash
ros2 launch hand_bringup hand.launch.py ui:=false
```

## Real Sensors, Simulated Motors

Connect the Pico on `/dev/ttyACM0`, ensure that no other process is using the
serial port, and run:

```bash
ros2 launch hand_bringup hand.launch.py sensors:=real motors:=sim
```

Do not touch the piezoelectric sensors during the first approximately 2.5
seconds while idle-noise calibration runs.

## Real Sensors And Real Motors

Only use this configuration after checking the motor IDs, port, baud rate,
mechanical limits and emergency-stop procedure:

```bash
ros2 launch hand_bringup hand.launch.py sensors:=real motors:=real
```

The default motor configuration is:

```text
port: /dev/ttyUSB0
baud: 9600
rate: 20 Hz
```

These values are stored in:

```text
src/hand_driver/config/hand_driver.yaml
```

## Running Individual Nodes

The combined launch file is preferred, but each node can also be started
separately after sourcing ROS2 and the workspace:

```bash
ros2 run hand_driver tactile_sim_node
ros2 run hand_driver hand_driver_node --ros-args -p sim:=true
ros2 run TH_tactile_control grasp_control_node
ros2 run TH_tactile_control force_controller_node
ros2 run hand_ui hand_ui_node
ros2 launch TH_ur_control ur.launch.py
```

For the real tactile path, replace the simulated sensor with:

```bash
ros2 run TH_raspberry_pi pico_serial_node
ros2 run TH_sensor_input tactile_processing_node
```

The plotting node remains optional:

```bash
ros2 run TH_sensor_input tactile_plotting_node
```

The plotting node should not change `/tactile/slip_magnitude` or
`/tactile/force` from their approximately 334 Hz processing rate.

---

# 38. Inspecting ROS2 Topics

List topics:

```bash
ros2 topic list
```

Inspect raw values:

```bash
ros2 topic echo /tactile/raw
```

Measure raw rate:

```bash
ros2 topic hz /tactile/raw
```

Inspect slip magnitude:

```bash
ros2 topic echo /tactile/slip_magnitude
```

Measure processed slip rate:

```bash
ros2 topic hz /tactile/slip_magnitude
```

Inspect force:

```bash
ros2 topic echo /tactile/force
```

Measure force rate:

```bash
ros2 topic hz /tactile/force
```

Inspect slip states:

```bash
ros2 topic echo /tactile/slip_detected
```

Inspect the selected grasp mode:

```bash
ros2 topic echo /tactile/grasp_mode
```

Inspect target forces:

```bash
ros2 topic echo /tactile/target_force
```

Inspect force error:

```bash
ros2 topic echo /tactile/force_error
```

Inspect normalized actuator command:

```bash
ros2 topic echo /tactile/actuator_command
```

Expected current rate for the main tactile topics is approximately:

```text
334 Hz
```

Minor variation is normal.

---

# 39. Current Closed-Loop Control Concept

The intended complete physical loop is:

```text
                  Grasp Mode Selection
                           │
                           ▼
                Active Finger Selection
                           │
                           │
                 Piezoelectric Sensors
                           │
                           ▼
                Corrected Slip Magnitude
                           │
                           ▼
                   Slip Hysteresis
                           │
                           ▼
                  Grasp-Level Slip
                           │
                           ▼
                Adaptive Grasp Control
                           │
                           ▼
                      Target Force
                           │
                           ▼
                     Force Error
                           │
                           ▼
                  Force Controller
                           │
                           ▼
                Normalized Command
                           │
                           ▼
              hand_driver_node
                           │
                           ▼
                    7 × MX-64
                           │
                           ▼
                      Robot Hand
                           │
                           ▼
                        Object
                           │
                           ▼
                          FSR
                           │
                           └──── Measured Force Feedback
```

Everything through `Normalized Command` has been implemented and tested in software.

The three grasp modes have also been tested using the tactile hardware and manual ROS2 mode selection.

---

# 40. Software Responsibility Boundaries

The packages and nodes should retain clear responsibilities.

```text
TH_raspberry_pi
"What are the raw ADC measurements?"
```

```text
TH_sensor_input / tactile_processing_node
"What physical force and slip signals are present?"
```

```text
TH_sensor_input / tactile_plotting_node
"How can the tactile data be visualized without affecting control?"
```

```text
TH_tactile_control / grasp_control_node
"Which grasp is active, which fingers participate, and what force should each contacting finger request?"
```

```text
TH_tactile_control / force_controller_node
"What correction is required to reach that requested force?"
```

```text
hand_driver
"How are five tactile force corrections and the selected grasp converted into commands for the seven-motor hand?"
```

Maintaining these boundaries makes the system easier to test, debug, tune and simulate.

---

# 41. Isaac Sim And Future Simulation

The ROS2 architecture can later support simulated tactile data if the simulator publishes the same sensor interface.

The desired abstraction is:

```text
Physical Pico
     OR
Simulation
     │
     ▼
/tactile/raw
     │
     ▼
Same Signal Processing
     │
     ▼
Same Grasp Controller
     │
     ▼
Same Force Controller
```

A simulated FSR channel can be derived from contact force or pressure.

A simulated piezoelectric slip signal may be derived from dynamic contact quantities such as:

- tangential slip velocity
- vibration
- rapid changes in contact force
- collision impulses

The physical and simulated systems should use the same five-finger ordering.

---

# 42. Important Prototype Limitations

The current system is functional, but several values are still prototype parameters rather than final validated constants.

These include:

- slip ON/OFF thresholds after baseline subtraction
- final contact thresholds
- maximum mechanically safe gripping force
- final proportional gain
- final force deadband
- actuator command limits
- individual FSR calibration curves
- long-term drift and temperature effects
- performance across different cable materials and diameters

The current 6 N target-force limit must not be interpreted as a certified safe-force limit.

---

# 43. Current Validation Summary

The following behavior has been physically verified.

## Acquisition

- all five piezo channels respond
- all five FSR channels respond
- CH1-CH5 mapping is correct on both ADCs
- raw data arrives in the correct 10-value order

## Processing

- `/tactile/raw` runs at approximately 334 Hz
- `/tactile/slip_magnitude` runs at approximately 334 Hz
- `/tactile/force` runs at approximately 334 Hz
- plotting no longer reduces the processing rate
- piezo slip release responds quickly after physical motion stops
- per-sensor startup baseline correction reduces idle slip magnitude

## Grasp Control

- Mode 1 activates only Thumb and Index
- Mode 1 ignores Middle, Ring and Pinky control inputs
- slip on Thumb or Index can increase whichever active pinch fingers currently have FSR contact
- Mode 2 activates all five fingers for a palm-supported can grasp
- Mode 3 activates all five fingers for a fingertip-only can grasp
- grasp-level slip can increase all active fingers that currently have FSR contact
- fingers without FSR contact do not receive target-force increases
- changing grasp mode resets the adaptive grasp state
- contact loss resets the affected force finger's adaptive state
- learned minimum force updates independently per force finger when slip returns during downward search
- all three grasp modes have been tested successfully using manual ROS2 mode selection

## Force Control

- positive error gives positive normalized command
- negative error gives negative normalized command
- deadband behavior works
- command saturation works
- watchdog behavior works
- all five tactile force channels are supported

---

# 44. Current Development Checklist

## Completed

- [x] 10-sensor tactile architecture
- [x] Palm tactile sensors removed by design
- [x] Five piezoelectric sensors installed and tested
- [x] Five FSR sensors installed and tested
- [x] Dual MCP3208 acquisition
- [x] Raspberry Pi Pico firmware
- [x] USB serial transport
- [x] ROS2 Pico bridge
- [x] `/tactile/raw` with 10 values
- [x] Correct CH1-CH5 mapping
- [x] Piezo high-pass filtering
- [x] Piezo low-pass filtering
- [x] Rectification
- [x] Envelope filtering
- [x] Per-sensor startup noise-floor calibration
- [x] Slip deadband
- [x] `/tactile/slip_magnitude` with 5 values
- [x] FSR ADC-to-Newton conversion
- [x] `/tactile/force` with 5 values
- [x] CSV logging
- [x] Separate live plotting node
- [x] Processing remains approximately 334 Hz with plotting enabled
- [x] Contact hysteresis
- [x] Slip hysteresis
- [x] `/tactile/grasp_mode` interface
- [x] Mode 1 - Cable Pinch
- [x] Mode 2 - Can Palm Grasp
- [x] Mode 3 - Can Fingertip Grasp
- [x] Mode-dependent active-finger selection
- [x] Grasp-level slip response
- [x] Grasp-state reset on mode change
- [x] All three grasp modes validated with tactile hardware
- [x] Adaptive target-force increase
- [x] Adaptive target-force reduction
- [x] Per-finger learned minimum force
- [x] Contact-loss reset behavior
- [x] `/tactile/slip_detected`
- [x] `/tactile/target_force`
- [x] Software force controller
- [x] Force deadband
- [x] Output saturation
- [x] Input watchdog
- [x] `/tactile/force_error`
- [x] `/tactile/actuator_command`
- [x] Step 9A software force-control validation
- [x] 7 × DYNAMIXEL MX-64 selected as hand actuators

## Remaining

- [ ] Revalidate final slip thresholds after baseline subtraction
- [ ] Mechanically assemble the robotic hand
- [ ] Identify exact MX-64 variant and communication interface
- [ ] Assign DYNAMIXEL actuator IDs
- [ ] Map seven actuators to the hand joints
- [ ] Determine actuator directions, zero positions and mechanical limits
- [ ] Determine safe actuator operating limits
- [x] Implement the initial Step 9B DYNAMIXEL actuator interface
- [x] Map five tactile force commands to the five flexion actuators
- [ ] Close physical force-feedback loop
- [ ] Tune `Kp` with real actuator dynamics
- [ ] Tune final force deadband
- [ ] Determine safe physical grip-force limit
- [ ] Consider individual FSR calibration for each finger
- [ ] Validate Mode 1 with real cable manipulation
- [ ] Validate Mode 2 with a palm-supported can
- [ ] Validate Mode 3 with a fingertip-only can grasp
- [x] Implement the UI for grasp-mode selection
- [ ] Validate actuator-level safety handling
- [ ] Validate emergency-stop behavior on hardware
- [x] Add complete ROS2 launch file
- [ ] Integrate simulation / Isaac Sim when required
- [ ] Perform final system-level validation

---

# 45. Current Project State Summary

The project has progressed from simulated tactile values to a working 10-sensor physical tactile system with selectable grasp modes and adaptive software force control.

The operational chain is now:

```text
5 Piezoelectric Sensors + 5 FSR Sensors
                 │
                 ▼
          Signal Conditioning
                 │
                 ▼
           2 × MCP3208
                 │
                 ▼
        Raspberry Pi Pico
                 │
                 ▼
           USB Serial
                 │
                 ▼
          ROS2 Raw Data
          approximately 334 Hz
                 │
                 ▼
          Signal Processing
                 │
        ┌────────┴────────┐
        ▼                 ▼
  Force [N]        Corrected Slip
        │                 │
        └────────┬────────┘
                 │
                 │       Grasp Mode
                 │        1 / 2 / 3
                 │           │
                 └─────┬─────┘
                       ▼
               Active Finger Set
                       │
                       ▼
              Grasp-Level Slip
                       │
                       ▼
             Adaptive Target Force
                       │
                       ▼
          Per-Finger Learned Minimum
                       │
                       ▼
                  Force Error
                       │
                       ▼
           Proportional Controller
                       │
                       ▼
          Normalized Actuator Command
```

The three current grasp modes are:

```text
1 - Cable Pinch
2 - Can Palm Grasp
3 - Can Fingertip Grasp
```

The next hardware layer is now known to use:

```text
7 × DYNAMIXEL MX-64
```

The primary remaining dependency is validating the physical seven-actuator
integration with the five-channel tactile force controller:

```text
Normalized Actuator Command
            │
            ▼
hand_driver_node
            │
            ▼
7 × MX-64
            │
            ▼
Robotic Hand
```

Once the hand is mechanically assembled and the exact DYNAMIXEL
configuration, joint mapping and safety limits are known, the complete
physical closed-loop force controller can be tuned and validated. -->
