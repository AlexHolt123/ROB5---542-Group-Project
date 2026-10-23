# Tactile Sensing and Slip Control System

This project implements a ROS2-based tactile sensing, slip detection, adaptive gripping-force, and force-control system for a robotic hand intended for cable and deformable linear object manipulation.

The system combines:

- 6 piezoelectric tactile sensors for slip and vibration detection
- 6 piezoresistive FSR sensors for contact and force measurement
- 2 × MCP3208 12-bit ADCs
- Raspberry Pi Pico H
- ROS2 Jazzy
- Piezoelectric signal filtering
- FSR force calibration
- Slip detection
- Live plotting
- CSV logging
- Adaptive target-force control
- Cable-specific minimum-force learning
- Closed-loop force-error control
- Normalized actuator command generation

The tactile sensor hardware, ADC acquisition, ROS2 processing, slip detection, adaptive target-force controller, and software force controller have been implemented and tested.

The physical actuator interface is not yet implemented because the robotic hand has not yet been fitted with actuators.

---

# 1. System Architecture

The current architecture is:

```text
          TACTILE HARDWARE

 Piezoelectric sensors       Piezoresistive sensors
          │                          │
          └────────────┬─────────────┘
                       │
                  Conditioning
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
                       │
                       ▼
               TH_sensor_input
            tactile_processing_node
                       │
          ┌────────────┴─────────────┐
          │                          │
          ▼                          ▼
  Signal Processing          Logging / Plotting
          │
     ┌────┴──────────┐
     ▼               ▼
/tactile/force   /tactile/slip_magnitude
     │               │
     └───────┬───────┘
             ▼
       TH_tactile_control
       grasp_control_node
             │
             ▼
    /tactile/target_force
             │
             ▼
      force_controller_node
             │
     ┌───────┴────────┐
     ▼                ▼
/tactile/force_error  /tactile/actuator_command
                              │
                              ▼
                   FUTURE ACTUATOR INTERFACE
                              │
                              ▼
                        Robotic Hand
```

The software force controller is implemented and has been tested using real FSR measurements.

The remaining physical closed-loop connection is:

```text
/tactile/actuator_command
          │
          ▼
   Actuator Interface
          │
          ▼
       Actuator
          │
          ▼
    Robotic Finger
          │
          ▼
        Cable
          │
          ▼
         FSR
          │
          └────────────── feedback
```

This part will be implemented once actuators are installed on the robotic hand.

---

# 2. ROS2 Packages

The system currently contains three primary ROS2 packages.

## TH_raspberry_pi

Responsible for communication between the Raspberry Pi Pico and ROS2.

Main responsibilities:

- Read serial packets from `/dev/ttyACM0`
- Parse complete 12-sensor scans
- Detect packet sequence errors
- Publish raw tactile sensor data

Main node:

```text
pico_serial_node
```

Published topic:

```text
/tactile/raw
```

---

## TH_sensor_input

Responsible for processing the raw tactile measurements.

Main responsibilities:

- Convert raw arrays into named sensor values
- Process piezoelectric signals
- Convert FSR ADC readings to Newtons
- Calculate slip magnitude
- Publish processed sensor information
- Live plotting
- CSV logging

Main node:

```text
tactile_processing_node
```

Subscribed topic:

```text
/tactile/raw
```

Published topics:

```text
/tactile/slip_magnitude
/tactile/force
```

---

## TH_tactile_control

Responsible for tactile interpretation, adaptive gripping-force generation, and software force control.

Current nodes:

```text
grasp_control_node
force_controller_node
```

### grasp_control_node

Responsibilities:

- Detect physical contact
- Detect slip
- Increase target force during slip
- Reduce target force after the grasp becomes stable
- Learn a cable-specific minimum gripping force
- Reset learned values when the object is released
- Publish desired gripping force

Subscribed topics:

```text
/tactile/force
/tactile/slip_magnitude
```

Published topics:

```text
/tactile/slip_detected
/tactile/target_force
```

### force_controller_node

Responsibilities:

- Compare target force with measured force
- Calculate force error
- Apply proportional force control
- Apply force deadband
- Saturate controller output
- Detect stale sensor data using a watchdog
- Publish a normalized actuator command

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

# 3. Sensor Configuration

The complete architecture contains 12 tactile sensors.

The sensor ordering is fixed throughout the system.

| Index | Sensor | Type |
|---:|---|---|
| 0 | ElecPalm_0 | Piezoelectric |
| 1 | ElecThumb_1 | Piezoelectric |
| 2 | ElecIndex_2 | Piezoelectric |
| 3 | ElecMiddle_3 | Piezoelectric |
| 4 | ElecRing_4 | Piezoelectric |
| 5 | ElecPinky_5 | Piezoelectric |
| 6 | ResisPalm_6 | Piezoresistive |
| 7 | ResisThumb_7 | Piezoresistive |
| 8 | ResisIndex_8 | Piezoresistive |
| 9 | ResisMiddle_9 | Piezoresistive |
| 10 | ResisRing_10 | Piezoresistive |
| 11 | ResisPinky_11 | Piezoresistive |

The mapping is stored in:

```text
Sensor_Config.py
```

Expected ADC mapping:

```text
MCP3208 Piezo ADC

CH0 -> ElecPalm_0
CH1 -> ElecThumb_1
CH2 -> ElecIndex_2
CH3 -> ElecMiddle_3
CH4 -> ElecRing_4
CH5 -> ElecPinky_5
```

```text
MCP3208 FSR ADC

CH0 -> ResisPalm_6
CH1 -> ResisThumb_7
CH2 -> ResisIndex_8
CH3 -> ResisMiddle_9
CH4 -> ResisRing_10
CH5 -> ResisPinky_11
```

Channels 6 and 7 on both MCP3208 ADCs are currently unused.

## Current physical test configuration

At the current development stage, one piezoelectric sensor and one FSR are physically connected.

They are treated as the Index sensor pair:

```text
Piezo ADC CH2 -> ElecIndex_2
FSR ADC CH2   -> ResisIndex_8
```

The remaining ten values are currently transmitted as zero so that the complete 12-sensor packet structure remains unchanged.

This allows the ROS2 architecture to remain identical when the remaining physical sensors are installed.

---

# 4. Raspberry Pi Pico / MCP3208 Wiring

The project uses SPI0 on the Raspberry Pi Pico.

| Signal | Pico GPIO | Pico Physical Pin | MCP3208 Pin |
|---|---:|---:|---:|
| SCK | GP18 | 24 | 13 |
| MOSI | GP19 | 25 | 11 |
| MISO | GP16 | 21 | 12 |
| CS FSR | GP17 | 22 | 10 |
| CS Piezo | GP20 | 26 | 10 |

Both MCP3208 ADCs share:

```text
SCK
MOSI
MISO
```

Each ADC has an individual Chip Select:

```text
GP17 -> FSR MCP3208
GP20 -> Piezo MCP3208
```

The MCP3208 ADCs are powered and referenced using:

```text
3.3 V
```

This is compatible with the Raspberry Pi Pico GPIO voltage level.

---

# 5. Raspberry Pi Pico Firmware

The Pico firmware is located inside the Raspberry Pi package.

Example location:

```text
src/
└── TH_raspberry_pi/
    └── TH_raspberry_pi/
        └── raspberry_pi_firmware/
            └── main.py
```

The firmware runs using MicroPython.

The Pico controls the acquisition timing.

Current sampling rate:

```text
500 complete scans / second
```

One complete scan is therefore generated approximately every:

```text
2 ms
```

Each packet retains space for all 12 sensors.

The current SPI configuration is approximately:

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

# 6. USB Packet Format

The Pico sends one complete sensor scan per line.

Format:

```text
DATA,<sequence>,<sensor0>,<sensor1>,...,<sensor11>
```

Current hardware example:

```text
DATA,15237,0,0,2048,0,0,0,0,0,1887,0,0,0
```

The current physical Index pair appears at:

```text
ElecIndex_2  -> sensor index 2
ResisIndex_8 -> sensor index 8
```

The complete order remains:

```text
DATA
│
├── sequence number
│
├── ElecPalm_0
├── ElecThumb_1
├── ElecIndex_2
├── ElecMiddle_3
├── ElecRing_4
├── ElecPinky_5
├── ResisPalm_6
├── ResisThumb_7
├── ResisIndex_8
├── ResisMiddle_9
├── ResisRing_10
└── ResisPinky_11
```

The sequence number is used to detect lost packets.

Example:

```text
DATA,100,...
DATA,101,...
DATA,103,...
```

indicates that packet `102` was missed.

---

# 7. Real Hardware and Simulation

The architecture was originally designed so that either simulated or physical sensor values could be used.

The common interface is:

```python
sensor_values
```

Everything after this variable remains identical.

## Current mode: real hardware

The current firmware uses:

```python
sensor_values = get_hardware_sensor_values()
```

The current physical implementation reads:

```python
piezo_index = read_mcp3208(
    2,
    CS_PIEZO
)

fsr_index = read_mcp3208(
    2,
    CS_FSR
)
```

and places the measurements into the complete 12-sensor array:

```text
0
0
Piezo Index
0
0
0
0
0
FSR Index
0
0
0
```

## Optional simulation mode

Simulation can still be used for software development.

Conceptually:

```text
SIMULATION

get_simulated_sensor_values()
           │
           ▼
      sensor_values
           │
           ▼
 USB / ROS2 / Processing
```

or:

```text
REAL HARDWARE

get_hardware_sensor_values()
           │
           ▼
      sensor_values
           │
           ▼
 USB / ROS2 / Processing
```

This separation should be preserved.

---

# 8. Hardware Validation

The real Pico, PCB and MCP3208 acquisition path has been tested.

The following pipeline is operational:

```text
Physical sensor
      ↓
PCB conditioning
      ↓
MCP3208
      ↓
Raspberry Pi Pico
      ↓
USB serial
      ↓
pico_serial_node
      ↓
/tactile/raw
```

The raw tactile topic has been measured at approximately:

```text
500 Hz
```

The current system therefore no longer depends on the original tactile simulation for normal testing.

---

# 9. Piezoelectric Signal Processing

The piezoelectric sensors are intended to detect dynamic events such as:

- vibration
- motion
- cable slip
- transient contact events
- rubbing

The current processing pipeline is:

```text
Raw ADC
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
Slip Magnitude
```

Sampling rate:

```text
500 Hz
```

Current filter parameters:

```text
High-pass cutoff: 10 Hz
Low-pass cutoff:  80 Hz
Envelope cutoff:   6 Hz
```

The high-pass filter removes the DC baseline.

Each piezoelectric sensor has its own independent filter state.

Filter memory must never be shared between different sensors.

## Current measured response

Approximate measurements from the real Index piezoelectric sensor:

```text
Still:
~4 slip magnitude

Small movement / tap:
~11

Light slipping:
~40

Hard rubbing:
~85
```

Current thresholds:

```text
Slip ON  = 30
Slip OFF = 15
```

These values have produced useful separation during current hardware tests.

---

# 10. Piezoresistive Signal Processing and Calibration

The FSR measurements are now converted from MCP3208 ADC counts into Newtons.

The current pipeline is:

```text
ADC measurement
      │
      ▼
Calibration curve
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

still contains raw ADC measurements, while:

```text
/tactile/force
```

contains calibrated force values in Newtons.

## Current FSR calibration

Calibration was performed using the current mechanical setup consisting of:

- FSR
- rubber finger/glove material
- 3D-printed force-transfer piece
- known masses

The FSR showed noticeable creep under constant load.

For this reason, calibration measurements were generally evaluated approximately 10 seconds after the load was applied.

Current calibration table:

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
| 3713.3 | 7.044 |

The conversion currently uses piecewise linear interpolation between calibration points.

Values above the highest calibrated ADC value are clamped to the maximum calibrated force.

The FSR response is strongly nonlinear.

The sensor provides good sensitivity at lower forces but begins to flatten significantly at larger forces.

In particular, the range above approximately 6 N currently provides relatively poor force resolution.

## Validation examples

For a known mass of approximately:

```text
180 g
```

expected force:

```text
~1.77 N
```

measured force was approximately:

```text
1.75 N immediately
1.92 N after approximately 10 seconds
```

For:

```text
310 g
```

expected force:

```text
~3.04 N
```

measured force was approximately:

```text
2.95 N immediately
3.00 N after approximately 10 seconds
```

This confirms that the calibration is useful for the current prototype while also demonstrating FSR creep and trial-to-trial variation.

The calibration applies to the current sensor and mechanical arrangement.

Additional FSR sensors may require individual calibration.

---

# 11. Adaptive Target-Force Controller

The adaptive grasp controller does not directly command the motors.

Instead, it answers:

```text
"What gripping force should the hand attempt to apply?"
```

The two tactile sensor types have different responsibilities:

```text
Piezoresistive sensor
-> How much force is currently applied?

Piezoelectric sensor
-> Is the cable slipping?
```

The controller uses three important force values.

## Contact reference force

```text
contact_reference_force
```

This is the measured force when physical contact is first detected.

It represents the initial contact condition and remains unchanged during the current grasp.

## Learned minimum force

```text
learned_min_force
```

This represents the lowest gripping force currently believed to be sufficient for the current cable.

It is reset when contact is lost.

## Target force

```text
target_force
```

This is the desired gripping force sent to the force controller.

---

# 12. Adaptive Minimum-Force Learning

The controller now learns a cable-specific lower force limit.

The sequence is approximately:

```text
Contact detected
      │
      ▼
Initial target force =
measured contact force
      │
      ▼
Slip detected
      │
      ▼
Increase target force
      │
      ▼
Slip stops
      │
      ▼
Wait
      │
      ▼
Slowly reduce target force
      │
      ▼
Slip occurs during reduction?
      │
     YES
      │
      ▼
Learn new minimum force
```

The learned minimum is calculated from:

```text
target force where slip returned
+
learning margin
```

Current learning margin:

```text
0.10 N
```

Example:

```text
Target reduced to 1.20 N
        │
        ▼
Slip occurs
        │
        ▼
1.20 N was insufficient
        │
        ▼
learned_min_force = 1.30 N
```

The controller will then avoid intentionally reducing below approximately:

```text
1.30 N
```

for the remainder of that grasp.

If slip later occurs again while the controller searches downward, the learned minimum can increase further.

When contact is lost:

```text
contact_reference_force = 0
learned_min_force = 0
target_force = 0
```

The next cable therefore starts with a new learning process.

Random transient slip does not automatically update the learned minimum.

The minimum is specifically updated when slip occurs while the controller is actively reducing force and searching for the minimum stable grip.

---

# 13. Current Adaptive Controller Parameters

Current parameters are expressed in physical force units.

```text
Contact ON threshold:
0.80 N

Contact OFF threshold:
0.40 N

Slip ON threshold:
30

Slip OFF threshold:
15

Target force increment:
0.25 N

Target force decrement:
0.10 N

Minimum-force learning margin:
0.10 N

Maximum target force:
6.0 N

Force increase cooldown:
0.50 s

Release delay:
1.0 s

Force decrease cooldown:
0.50 s
```

The current:

```text
6.0 N
```

maximum is primarily based on the useful range of the current FSR calibration.

It must not yet be considered a validated mechanical safety limit.

The final maximum gripping force must account for:

- cable limits
- robotic hand limits
- actuator limits
- sensor limits
- mechanical design
- safety requirements

---

# 14. Slip Detection Hysteresis

Slip detection uses two thresholds.

Slip begins when:

```text
slip magnitude >= 30
```

Slip ends when:

```text
slip magnitude <= 15
```

This creates hysteresis.

Without hysteresis, a signal near a single threshold could repeatedly switch between:

```text
SLIP
NO SLIP
SLIP
NO SLIP
```

Using separate ON and OFF thresholds produces more stable detection.

---

# 15. Force Controller

The software force controller has now been implemented.

It answers:

```text
"What actuator correction is required to move measured force toward target force?"
```

The force error is:

```text
force_error =
target_force - measured_force
```

The first implementation uses proportional control:

```text
command = Kp × force_error
```

Current gain:

```text
Kp = 0.40
```

The output is normalized:

```text
-1.0 = maximum opening correction
 0.0 = hold
+1.0 = maximum closing correction
```

The controller output is saturated to:

```text
-1.0 ... +1.0
```

## Force deadband

A small deadband prevents constant reaction to minor FSR noise.

Current deadband:

```text
±0.05 N
```

Example:

```text
Target   = 3.00 N
Measured = 2.97 N

Error = +0.03 N
```

Since the error is inside the deadband:

```text
Command = 0.00
```

## Example positive error

```text
Target   = 3.00 N
Measured = 1.50 N

Error = +1.50 N
```

Using:

```text
Kp = 0.40
```

gives:

```text
Command = +0.60
```

This means the future actuator should move in the direction that increases gripping force.

## Example negative error

```text
Target   = 3.00 N
Measured = 3.50 N

Error = -0.50 N

Command = -0.20
```

This means the actuator should move in the direction that reduces gripping force.

---

# 16. Force Controller Watchdog

The force controller contains a data watchdog.

Current timeout:

```text
0.25 s
```

If either target-force data or measured-force data becomes stale, the controller sets the normalized actuator command to:

```text
0.0
```

This prevents the force controller from continuing to issue old commands when tactile data is no longer updating.

Additional actuator-level safety behavior will be required when the physical actuator interface is implemented.

---

# 17. Step 9A Validation

The software force controller has been tested using the real FSR.

The following behavior has been verified:

- Force error changes correctly as FSR pressure changes
- Positive error produces a positive correction command
- Negative error produces a negative correction command
- Small errors inside the deadband produce zero correction
- Target-force increases caused by slip are correctly received
- Target-force reduction after slip stops is correctly received
- Updated learned minimum forces are correctly followed
- The force controller continues to respond correctly as the adaptive controller changes its target

Therefore:

```text
Step 9A — Software force controller
STATUS: IMPLEMENTED AND TESTED
```

The complete physical closed loop has not yet been validated because the robotic hand currently has no actuators.

---

# 18. Step 9B - Future Actuator Interface

The remaining part of the physical force-control system is:

```text
/tactile/actuator_command
          │
          ▼
    Actuator Interface
          │
          ▼
     Physical Actuator
          │
          ▼
       Finger Motion
          │
          ▼
      Contact Force
          │
          ▼
          FSR
          │
          └──────── feedback
```

Step 9B is intentionally postponed until the robotic hand is fitted with actuators.

The actuator interface must be designed based on the actual hardware.

Important information required before implementation includes:

- actuator type
- actuator model
- control interface
- position / velocity / torque / current control
- command range
- direction convention
- gear ratio
- mechanical limits
- actuator feedback
- maximum safe command
- emergency stop behavior

The current normalized command should not be connected directly to unknown actuator hardware.

---

# 19. ROS2 Topics

## /tactile/raw

Contains raw ADC data from all 12 tactile sensor positions.

Type:

```text
std_msgs/msg/Int32MultiArray
```

Number of values:

```text
12
```

Order:

```text
ElecPalm
ElecThumb
ElecIndex
ElecMiddle
ElecRing
ElecPinky
ResisPalm
ResisThumb
ResisIndex
ResisMiddle
ResisRing
ResisPinky
```

Current physical testing produces real values for the Index piezo and FSR channels and zeros for currently unconnected channels.

---

## /tactile/slip_magnitude

Contains processed slip magnitude for the six piezoelectric sensor regions.

Type:

```text
std_msgs/msg/Float32MultiArray
```

Order:

```text
Palm
Thumb
Index
Middle
Ring
Pinky
```

---

## /tactile/force

Contains calibrated FSR force.

Type:

```text
std_msgs/msg/Float32MultiArray
```

Units:

```text
Newtons
```

Order:

```text
Palm
Thumb
Index
Middle
Ring
Pinky
```

---

## /tactile/slip_detected

Contains the current slip state.

Type:

```text
std_msgs/msg/Int32MultiArray
```

Example:

```text
0 0 1 0 0 0
```

means:

```text
Index finger slip detected
```

---

## /tactile/target_force

Contains the desired gripping force determined by the adaptive grasp controller.

Type:

```text
std_msgs/msg/Float32MultiArray
```

Units:

```text
Newtons
```

Example:

```text
0.0
0.0
2.5
0.0
0.0
0.0
```

means:

```text
Index target force = 2.5 N
```

---

## /tactile/force_error

Contains:

```text
target_force - measured_force
```

for each tactile region.

Type:

```text
std_msgs/msg/Float32MultiArray
```

Units:

```text
Newtons
```

Positive values mean the measured force is below the target.

Negative values mean the measured force is above the target.

---

## /tactile/actuator_command

Contains the normalized output of the force controller.

Type:

```text
std_msgs/msg/Float32MultiArray
```

Range:

```text
-1.0 ... +1.0
```

Meaning:

```text
-1.0 = opening / force-reduction correction
 0.0 = hold
+1.0 = closing / force-increase correction
```

This topic is not yet connected to physical actuators.

---

# 20. Live Plotting

`TH_sensor_input` provides live Matplotlib plots.

Three plots are currently displayed:

```text
Piezoelectric Raw Signals

Processed Slip Magnitude

Piezoresistive Raw Signals
```

Typical plotting configuration:

```text
Moving window:
5 seconds

Plot refresh:
~10 Hz

Sensor acquisition:
500 Hz
```

Plotting is intentionally slower than acquisition.

The GUI must never determine the tactile sensor sampling rate.

The Raspberry Pi Pico remains responsible for the 500 Hz acquisition timing.

---

# 21. CSV Logging

Sensor data is logged to:

```text
logs/sensor_log.csv
```

The file is overwritten each time the tactile processing node is started.

The log contains information including:

- time
- raw values
- piezoelectric filtered values
- slip magnitude
- FSR measurements
- processed force signal

The processed FSR force is now expressed in Newtons after calibration.

---

# 22. Development Environment

Current development environment:

```text
Ubuntu Linux
ROS2 Jazzy
Python 3
MicroPython on Raspberry Pi Pico H
```

Useful Ubuntu dependencies:

```bash
sudo apt install python3-serial
sudo apt install micropython-mpremote
```

If `ros2` is unavailable:

```bash
source /opt/ros/jazzy/setup.bash
```

---

# 23. Raspberry Pi Pico MicroPython Setup

The Raspberry Pi Pico uses MicroPython.

To install MicroPython:

1. Disconnect the Pico.
2. Hold the `BOOTSEL` button.
3. Connect the Pico using USB while holding `BOOTSEL`.
4. Release `BOOTSEL`.
5. The Pico should appear as:

```text
RPI-RP2
```

6. Copy the correct Raspberry Pi Pico `.uf2` MicroPython firmware onto the Pico.

After rebooting, the Pico should normally appear as:

```text
/dev/ttyACM0
```

Check using:

```bash
ls /dev/ttyACM*
```

---

# 24. Uploading Pico Firmware

To temporarily run local firmware:

```bash
mpremote connect /dev/ttyACM0 run \
src/TH_raspberry_pi/TH_raspberry_pi/raspberry_pi_firmware/main.py
```

To permanently copy it onto the Pico:

```bash
mpremote connect /dev/ttyACM0 fs cp \
src/TH_raspberry_pi/TH_raspberry_pi/raspberry_pi_firmware/main.py \
:main.py
```

Then reset:

```bash
mpremote connect /dev/ttyACM0 reset
```

The Pico automatically executes:

```text
/main.py
```

when it starts.

Do not leave `mpremote` connected while the ROS2 serial bridge is running.

Only one process should access:

```text
/dev/ttyACM0
```

at a time.

---

# 25. Building the ROS2 Workspace

From the repository root:

```bash
cd ~/Desktop/TactileHand/ROB5---542-Group-Project
```

Source ROS2:

```bash
source /opt/ros/jazzy/setup.bash
```

Build:

```bash
colcon build --symlink-install
```

Source the workspace:

```bash
source install/setup.bash
```

To build only the tactile control package:

```bash
colcon build \
    --packages-select TH_tactile_control \
    --symlink-install
```

Generated ROS2 folders should not be committed:

```text
build/
install/
log/
```

They should remain in `.gitignore`.

---

# 26. Running the Current Complete Software System

Four ROS2 nodes are currently used.

## Terminal 1 - Pico Bridge

```bash
cd ~/Desktop/TactileHand/ROB5---542-Group-Project

source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 run TH_raspberry_pi pico_serial_node
```

---

## Terminal 2 - Tactile Processing

```bash
cd ~/Desktop/TactileHand/ROB5---542-Group-Project

source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 run TH_sensor_input tactile_processing_node
```

This node provides:

```text
Signal filtering
FSR force conversion
Slip calculation
Live plotting
CSV logging
Processed ROS2 sensor topics
```

---

## Terminal 3 - Adaptive Grasp Controller

```bash
cd ~/Desktop/TactileHand/ROB5---542-Group-Project

source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 run TH_tactile_control grasp_control_node
```

---

## Terminal 4 - Force Controller

```bash
cd ~/Desktop/TactileHand/ROB5---542-Group-Project

source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 run TH_tactile_control force_controller_node
```

---

# 27. Inspecting ROS2 Topics

List topics:

```bash
ros2 topic list
```

Inspect raw tactile data:

```bash
ros2 topic echo /tactile/raw
```

Check acquisition frequency:

```bash
ros2 topic hz /tactile/raw
```

Expected:

```text
approximately 500 Hz
```

Inspect slip magnitude:

```bash
ros2 topic echo /tactile/slip_magnitude
```

Inspect force:

```bash
ros2 topic echo /tactile/force
```

Inspect slip detection:

```bash
ros2 topic echo /tactile/slip_detected
```

Inspect target force:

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

---

# 28. Current Closed-Loop Control Concept

The complete intended control structure is:

```text
                 PIEZOELECTRIC SENSOR
                         │
                         ▼
                  Slip Magnitude
                         │
                         ▼
                  Slip Detection
                         │
                         ▼
              Adaptive Grasp Controller
                         │
                         ▼
                    Target Force
                         │
                         ▼
                   ┌──────────┐
                   │    -     │◄───────────────┐
                   └────┬─────┘                │
                        │                      │
                        ▼                      │
                   Force Error                 │
                        │                      │
                        ▼                      │
                 Force Controller              │
                        │                      │
                        ▼                      │
              Normalized Command               │
                        │                      │
                        ▼                      │
               Actuator Interface              │
                        │                      │
                        ▼                      │
                     Motor                     │
                        │                      │
                        ▼                      │
                  Robot Finger                 │
                        │                      │
                        ▼                      │
                      Cable                    │
                        │                      │
                        ▼                      │
                 Piezoresistive FSR            │
                        │                      │
                        └──── Measured Force ──┘
```

Everything up to:

```text
Normalized Command
```

has been implemented and tested.

The remaining:

```text
Normalized Command
        ↓
Actuator Interface
        ↓
Motor
```

will be implemented once the physical actuators are available.

---

# 29. Isaac Sim Integration

The architecture remains compatible with future Isaac Sim integration.

A simulated tactile interface should publish the same 12-value structure:

```text
/tactile/raw
```

This allows:

```text
Physical Pico
     OR
Isaac Sim
     OR
Software Simulation
      │
      ▼
/tactile/raw
      │
      ▼
Same tactile processing
      │
      ▼
Same slip detection
      │
      ▼
Same adaptive grasp controller
      │
      ▼
Same force controller
```

## Simulated piezoresistive signal

Can be generated from:

```text
Normal contact force
Finger-object interaction
Contact pressure
```

## Simulated piezoelectric signal

Can be generated from:

```text
Tangential contact velocity
Slip velocity
Changes in contact force
Vibration
Collision impulses
```

The current ROS2 processing architecture should therefore require minimal modification when Isaac Sim is introduced.

---

# 30. Software Responsibilities

The software should remain separated into clear responsibilities.

```text
TH_raspberry_pi

"What are the raw ADC measurements?"
```

```text
TH_sensor_input

"What is being sensed physically?"
```

```text
grasp_control_node

"What gripping force should be requested?"
```

```text
force_controller_node

"What correction is required to reach that force?"
```

```text
Future actuator interface

"How is that correction sent to the physical actuator?"
```

The tactile processing node should not directly control actuators.

This separation makes the system easier to:

- debug
- simulate
- test
- tune
- replace hardware components
- integrate with Isaac Sim

---

# 31. Important Development Notes

The current system uses real sensor data, but several parameters will still require further validation once the complete robotic hand is assembled.

In particular:

```text
Final force-controller gain
Final deadband
Maximum safe grip force
Actuator command limits
Mechanical limits
Slip thresholds for the complete hand
FSR calibration for additional fingers
```

must be validated experimentally.

The Pico should remain responsible for sensor acquisition timing.

Plotting, logging and ROS2 processing must not determine the ADC sampling rate.

Expected tactile acquisition rate:

```text
500 Hz
```

The current force-controller values:

```text
Kp = 0.40
deadband = 0.05 N
```

are development values.

They should not be considered final until the real actuator dynamics are known.

---

# 32. Current Development Status

## Implemented and Tested

- [x] 12-sensor architecture
- [x] Sensor mapping
- [x] Software sensor simulation
- [x] 500 Hz acquisition architecture
- [x] Physical PCB
- [x] MCP3208 SPI acquisition
- [x] Dual MCP3208 Chip Select architecture
- [x] Raspberry Pi Pico MicroPython firmware
- [x] USB serial communication
- [x] ROS2 Pico bridge
- [x] `/tactile/raw`
- [x] Real Index piezoelectric sensor acquisition
- [x] Real Index FSR acquisition
- [x] Piezoelectric signal filtering
- [x] Slip magnitude calculation
- [x] Real slip characterization
- [x] Slip hysteresis
- [x] `/tactile/slip_magnitude`
- [x] FSR calibration
- [x] ADC-to-Newton conversion
- [x] `/tactile/force` in Newtons
- [x] Live plotting
- [x] CSV logging
- [x] Contact detection
- [x] `/tactile/slip_detected`
- [x] Adaptive target-force logic
- [x] `/tactile/target_force`
- [x] Target-force increase during slip
- [x] Target-force reduction after stable grasp
- [x] Cable-specific learned minimum force
- [x] Learned-minimum reset after contact loss
- [x] Software force-error controller
- [x] Force deadband
- [x] Controller output saturation
- [x] Controller input watchdog
- [x] `/tactile/force_error`
- [x] `/tactile/actuator_command`
- [x] Step 9A software force-controller validation
- [x] Simulation-to-real-hardware abstraction

## Partially Implemented / Waiting for Remaining Hardware

- [ ] Install remaining piezoelectric sensors
- [ ] Install remaining FSR sensors
- [ ] Verify all 12 physical channels
- [ ] Calibrate each additional FSR
- [ ] Validate slip thresholds on all fingers
- [ ] Determine final safe gripping-force limit
- [ ] Install robotic hand actuators
- [ ] Characterize actuator response

## Future Development

- [ ] Physical actuator interface
- [ ] Connect normalized controller command to actuators
- [ ] Close the physical force-feedback loop
- [ ] Tune `Kp` using the real hand
- [ ] Tune force deadband using the real hand
- [ ] Validate measured force convergence to target force
- [ ] Validate adaptive slip recovery with physical actuators
- [ ] Validate learned minimum force on different cables
- [ ] Implement actuator safety limits
- [ ] Implement emergency-stop behavior
- [ ] Isaac Sim tactile integration
- [ ] ROS2 launch file for the complete tactile stack
- [ ] Optional automatic hardware/simulation selection
- [ ] Custom ROS2 tactile message types if required
- [ ] Full system-level validation

---

# 33. Current Project State Summary

The current prototype has progressed from simulated tactile data to real tactile sensing and force-control logic.

The following chain is operational:

```text
Physical tactile sensors
        ↓
PCB conditioning
        ↓
MCP3208 ADCs
        ↓
Raspberry Pi Pico
        ↓
USB serial
        ↓
ROS2 raw tactile data
        ↓
Signal processing
        ↓
Force [N] + Slip Magnitude
        ↓
Contact / Slip Detection
        ↓
Adaptive Target Force
        ↓
Cable-Specific Minimum Force Learning
        ↓
Force Error
        ↓
Proportional Force Controller
        ↓
Normalized Actuator Command
```

The primary remaining hardware dependency is:

```text
Normalized Actuator Command
        ↓
Physical Actuator Interface
        ↓
Robot Hand Actuators
```