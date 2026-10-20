# Tactile Sensing and Slip Control System

This project implements a ROS2-based tactile sensing and slip detection system for a robotic hand.

The system combines:

- 6 piezoelectric tactile sensors for slip/vibration detection
- 6 piezoresistive sensors for contact/force measurement
- 2 × MCP3208 12-bit ADCs
- Raspberry Pi Pico H
- ROS2 Jazzy
- Signal filtering and slip detection
- Live plotting
- CSV logging
- Adaptive target-force control

The software has been designed so that simulated sensor values can later be replaced by real sensor measurements without changing the rest of the ROS2 pipeline.

---

# 1. System Architecture

The current architecture is:

```text
               TACTILE HARDWARE / SIMULATION

    Piezoelectric sensors      Piezoresistive sensors
            │                         │
            └───────────┬─────────────┘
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
             ┌──────────┴──────────┐
             ▼                     ▼
      Signal Processing      Logging / Plotting
             │
      ┌──────┴─────────┐
      ▼                ▼
/tactile/force   /tactile/slip_magnitude
      │                │
      └───────┬────────┘
              ▼
       TH_tactile_control
       grasp_control_node
              │
              ▼
     /tactile/target_force
```

The actuator force controller is **not implemented yet**.

The future architecture will extend this with:

```text
/tactile/target_force
          +
   /tactile/force
          │
          ▼
    Force Controller
          │
          ▼
   Actuator Interface
          │
          ▼
     Robotic Hand
```

This part will be implemented when the physical sensors, PCB and actuators are available.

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

Main ROS2 node:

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

- Convert raw ROS2 arrays into named sensor values
- Process piezoelectric signals
- Process piezoresistive signals
- Calculate slip magnitude
- Publish processed sensor information
- Live plotting
- CSV logging

Main ROS2 node:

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

Responsible for interpreting tactile information and determining the desired gripping force.

Main responsibilities:

- Detect physical contact
- Detect slip
- Increase target force when slip occurs
- Reduce target force after the grasp becomes stable
- Publish desired gripping force

Main ROS2 node:

```text
grasp_control_node
```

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

---

# 3. Sensor Configuration

There are 12 tactile sensors.

The sensor ordering is fixed throughout the complete system.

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

The expected ADC layout is:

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

Each ADC has an individual Chip Select.

```text
GP17 -> FSR MCP3208
GP20 -> Piezo MCP3208
```

The MCP3208 ADCs are powered using:

```text
3.3 V
```

This is important because the Raspberry Pi Pico GPIO pins are not 5 V tolerant.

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

The firmware runs using **MicroPython**, not normal desktop Python.

The Pico controls the acquisition timing.

Current sampling rate:

```text
500 complete scans / second
```

Therefore one complete 12-sensor scan is generated every:

```text
2 ms
```

Each scan contains all 12 sensors.

---

# 6. USB Packet Format

The Pico sends one complete sensor scan per line.

Format:

```text
DATA,<sequence>,<sensor0>,<sensor1>,...,<sensor11>
```

Example:

```text
DATA,15237,2048,2047,2052,2049,2046,2048,301,298,1302,302,299,300
```

The order is:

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

The sequence number makes it possible to detect lost packets.

Example:

```text
DATA,100,...
DATA,101,...
DATA,103,...
```

This means packet `102` was missed.

---

# 7. Simulation vs Real Hardware

The most important design principle in the Pico firmware is that the complete system operates on:

```python
sensor_values
```

Everything after `sensor_values` is identical regardless of whether the values originate from simulation or real ADC measurements.

## Current simulation mode

Currently the firmware uses:

```python
sensor_values = get_simulated_sensor_values(
    sequence_number
)
```

## Real hardware mode

When the PCB and tactile sensors are ready, change this to:

```python
sensor_values = get_hardware_sensor_values()
```

Nothing below this point should need to change.

The architecture is therefore:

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

and:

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

# 8. Current Pico Simulation

The Pico firmware currently contains a tactile simulation used to test the complete ROS2 system before the PCB and sensors are available.

Typical baseline values:

```text
Piezoelectric:
approximately 2048 ± small noise

Piezoresistive:
approximately 300 ± small noise
```

The current simulation primarily tests the Index finger.

Current test cycle:

```text
0–1 s
No contact

1–2 s
Index finger contact

2–3 s
Index contact + simulated slip

3–8 s
Contact remains but slip stops

8–10 s
No contact
```

During contact:

```text
ResisIndex_8 ≈ 1300
```

During simulated slip:

```text
ElecIndex_2 ≈ 2048 ± vibration
```

The simulation repeats automatically.

These values are only used for software testing and should not be interpreted as physical force measurements.

---

# 9. Piezoelectric Signal Processing

The piezoelectric sensors are intended for detecting dynamic events such as:

- vibration
- movement
- cable slip
- transient contact events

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
Low-pass cutoff: 80 Hz
Envelope cutoff: 6 Hz
```

The high-pass filter removes the DC baseline.

This means the program does not require the physical piezoelectric baseline to be exactly:

```text
2048
```

Each piezoelectric sensor has its own independent filter memory.

Filter state must never be shared between different sensors.

---

# 10. Piezoresistive Signal Processing

At the moment, the piezoresistive measurements are passed directly through the processing system:

```text
ADC value -> force_signal
```

Therefore:

```text
/tactile/force
```

currently contains ADC counts, **not Newtons**.

For example:

```text
300
1300
```

are currently arbitrary ADC measurements.

When the physical piezoresistive sensors are available, they must be calibrated.

The future pipeline should be:

```text
ADC measurement
      │
      ▼
Calibration function
      │
      ▼
Force [N]
```

After calibration:

```text
/tactile/force
```

should publish physical force values in Newtons.

Example:

```text
data:
- 0.0
- 2.4
- 3.1
- 1.8
- 2.0
- 1.9
```

Each piezoresistive sensor may require an individual calibration function.

---

# 11. Adaptive Target Force Controller

The current grasp controller does **not** directly control motor power.

Instead, it determines the desired gripping force.

This separation is intentional.

The two tactile sensor types have different responsibilities:

```text
Piezoresistive sensor
-> How much force is currently applied?

Piezoelectric sensor
-> Is the object slipping?
```

The current controller behaves approximately as follows:

```text
Contact detected
      │
      ▼
Initial target force =
measured contact force
      │
      ▼
Slip detected?
      │
     YES
      │
      ▼
Increase target force
      │
      ▼
Slip stops?
      │
     YES
      │
      ▼
Wait
      │
      ▼
Slowly reduce target force
```

The target force is published on:

```text
/tactile/target_force
```

The target-force values are currently ADC units because the physical force sensors have not yet been calibrated.

After calibration, the target-force topic should use Newtons.

---

# 12. Current Controller Parameters

The current parameters are intended for **simulation only**.

Typical values currently include:

```text
Contact threshold:
600 ADC units

Slip ON threshold:
30

Slip OFF threshold:
15

Target force increment:
100 ADC units

Target force decrement:
25 ADC units

Maximum target force:
3000 ADC units

Force increase cooldown:
0.5 s

Release delay:
1.0 s

Force decrease cooldown:
0.5 s
```

These parameters must be experimentally tuned using the physical system.

They should not be considered final values.

---

# 13. Slip Detection Hysteresis

Slip detection uses two different thresholds.

Slip begins when:

```text
slip magnitude >= slip_on_threshold
```

Slip ends when:

```text
slip magnitude <= slip_off_threshold
```

For example:

```text
Slip ON  = 30
Slip OFF = 15
```

This creates hysteresis.

Without hysteresis, a signal close to one threshold could repeatedly produce:

```text
SLIP
NO SLIP
SLIP
NO SLIP
SLIP
```

The two-threshold system makes the detection more stable.

---

# 14. ROS2 Topics

## /tactile/raw

Contains raw data from all 12 sensors.

Type:

```text
std_msgs/msg/Int32MultiArray
```

Contains:

```text
12 values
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

Contains the six piezoresistive measurements.

Type:

```text
std_msgs/msg/Float32MultiArray
```

Currently:

```text
ADC units
```

Future:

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

The array order is:

```text
Palm
Thumb
Index
Middle
Ring
Pinky
```

---

## /tactile/target_force

Contains the desired gripping force determined by the adaptive grasp controller.

Type:

```text
std_msgs/msg/Float32MultiArray
```

Example:

```text
0
0
1500
0
0
0
```

currently means approximately:

```text
Index target force = 1500 ADC units
```

After force calibration, this topic should instead represent Newtons.

---

# 15. Live Plotting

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
10 Hz

Sensor acquisition:
500 Hz
```

Plotting is intentionally slower than acquisition.

The GUI should never determine the tactile sensor sampling rate.

The Raspberry Pi Pico remains responsible for the 500 Hz acquisition timing.

---

# 16. CSV Logging

Sensor data is logged to:

```text
logs/sensor_log.csv
```

The CSV file is overwritten every time the tactile processing node is started.

This prevents large numbers of test CSV files from accumulating.

The log currently contains:

- Time
- Raw values for all sensors
- Piezoelectric band-pass values
- Slip magnitude
- Piezoresistive force signal

---

# 17. Development Environment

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

Matplotlib may also be required:

```bash
python3 -m pip install matplotlib
```

If the `ros2` command is unavailable:

```bash
source /opt/ros/jazzy/setup.bash
```

---

# 18. Raspberry Pi Pico MicroPython Setup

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

# 19. Uploading Pico Firmware

To temporarily run the local firmware:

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

Then reset the Pico:

```bash
mpremote connect /dev/ttyACM0 reset
```

The Pico automatically executes:

```text
/main.py
```

when it starts.

Do not leave `mpremote` connected while the ROS2 serial node is running.

Only one program should access:

```text
/dev/ttyACM0
```

at a time.

---

# 20. Building the ROS2 Workspace

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
```

Build the complete workspace:

```bash
colcon build --symlink-install
```

Then source it:

```bash
source install/setup.bash
```

The following generated ROS2 folders should not be committed to Git:

```text
build/
install/
log/
```

They should remain in `.gitignore`.

---

# 21. Running the Complete System

Three ROS2 nodes currently need to run.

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
Slip calculation
Live plotting
CSV logging
ROS2 processed sensor topics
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

# 22. Inspecting ROS2 Topics

List all topics:

```bash
ros2 topic list
```

Inspect raw tactile data:

```bash
ros2 topic echo /tactile/raw
```

Check raw tactile acquisition frequency:

```bash
ros2 topic hz /tactile/raw
```

Expected rate:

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

Inspect adaptive target force:

```bash
ros2 topic echo /tactile/target_force
```

---

# 23. Switching From Simulation to Real Hardware

When the PCB and physical sensors arrive, use the following procedure.

## Step 1 - Verify the PCB

Verify:

```text
MCP3208 #1:
Piezoelectric sensors on CH0-CH5

MCP3208 #2:
Piezoresistive sensors on CH0-CH5
```

Verify:

```text
3.3 V supply
Shared SPI bus
Correct Chip Select wiring
Common ground
```

---

## Step 2 - Test Raw MCP3208 Acquisition

The Pico firmware already contains:

```python
get_hardware_sensor_values()
```

Run the firmware directly and verify that all twelve values change correctly.

Since the MCP3208 is a 12-bit ADC, all valid measurements should remain between:

```text
0-4095
```

---

## Step 3 - Change Sensor Source

In the Raspberry Pi Pico firmware, change:

```python
sensor_values = get_simulated_sensor_values(
    sequence_number
)
```

to:

```python
sensor_values = get_hardware_sensor_values()
```

No other part of the communication or ROS2 pipeline should need to change.

---

## Step 4 - Verify ROS2 Transport

Run:

```bash
ros2 topic echo /tactile/raw
```

Then:

```bash
ros2 topic hz /tactile/raw
```

Confirm:

```text
12 changing sensor values
approximately 500 Hz
```

---

## Step 5 - Characterize the Piezoelectric Sensors

Record physical measurements for:

```text
No contact
Normal grasp
Intentional cable slip
Hand movement without slip
External vibration
Impacts
Cable movement
```

Use these measurements to validate or tune:

```text
High-pass cutoff
Low-pass cutoff
Envelope cutoff
Slip ON threshold
Slip OFF threshold
```

The current values are:

```text
High-pass = 10 Hz
Low-pass = 80 Hz
Envelope = 6 Hz
```

These values must be validated experimentally.

---

## Step 6 - Calibrate the Piezoresistive Sensors

Apply known forces to each sensor.

Example calibration points:

```text
0 N
1 N
2 N
3 N
4 N
5 N
...
```

Record the corresponding ADC values.

Create a calibration relationship:

```text
ADC -> Force [N]
```

Each sensor may require its own calibration curve.

After calibration:

```text
/tactile/force
```

should publish Newtons instead of ADC units.

---

## Step 7 - Update Controller Parameters

After calibration, replace all temporary ADC-based controller values.

Current example:

```text
force_increment = 100 ADC
max_target_force = 3000 ADC
```

Future example:

```text
force_increment = 0.25 N
max_target_force = X N
```

The maximum permitted gripping force should be selected based on:

```text
Sensor limits
Cable/object limits
Robotic hand limits
Actuator limits
Safety requirements
```

---

# 24. Future Force Controller

The current adaptive grasp controller answers:

```text
"What gripping force do we want?"
```

It does not yet answer:

```text
"What motor command will produce that gripping force?"
```

The future force controller will calculate:

```text
force_error =
target_force - measured_force
```

Conceptually:

```text
Target Force
      │
      ▼
      (-) <──────── Measured Force
      │
      ▼
 Force Error
      │
      ▼
Force Controller
      │
      ▼
Actuator Command
      │
      ▼
Motor / Robotic Finger
      │
      ▼
Object
      │
      ▼
Piezoresistive Sensor
      │
      └────────────── feedback
```

The force controller may initially use proportional control:

```text
P controller
```

and later be upgraded if necessary to:

```text
PI
PID
```

This controller should be designed and tuned using the physical robotic hand rather than a synthetic actuator model.

---

# 25. Isaac Sim Integration

The current architecture is intentionally compatible with future Isaac Sim integration.

A future Isaac Sim interface should produce the same tactile sensor structure:

```text
12 sensor values
```

and publish:

```text
/tactile/raw
```

This would allow:

```text
Real Pico
    OR
Isaac Sim
    OR
Software Simulation
       │
       ▼
/tactile/raw
       │
       ▼
Same processing
Same slip detection
Same grasp adaptation
```

The Isaac simulation should model the sensors as follows.

## Piezoresistive Simulation

Can be generated from:

```text
Contact force
Normal force
Finger-object interaction
```

## Piezoelectric Simulation

Can be generated from:

```text
Tangential contact velocity
Slip velocity
Changes in contact force
Vibration
Collision impulses
```

The tactile processing ROS2 packages should therefore require minimal changes when Isaac Sim integration is added.

---

# 26. Software Responsibilities

The software should remain separated into clear responsibilities.

```text
TH_raspberry_pi

"What are the raw ADC measurements?"
```

```text
TH_sensor_input

"What is being sensed?"
```

```text
TH_tactile_control

"What gripping force is required?"
```

```text
Future Force Controller

"What actuator command is required to reach that force?"
```

```text
Future Actuator Interface

"Send the command to the physical motor."
```

Avoid directly controlling actuators from `TH_sensor_input`.

This separation makes the system easier to debug, simulate and replace hardware components.

---

# 27. Important Development Notes

Do not assume simulation thresholds are valid for real hardware.

The following values are temporary:

```text
ADC baselines
Contact threshold
Slip thresholds
Force increments
Force decrements
Maximum target force
Timing parameters
```

They must be experimentally determined.

The Pico should remain responsible for the sensor acquisition frequency.

Plotting, logging and ROS2 processing should never control the ADC sampling rate.

The expected tactile acquisition rate is:

```text
500 Hz
```

---

# 28. Current Development Status

## Implemented and Tested

- [x] 12-sensor configuration
- [x] Software sensor simulation
- [x] 500 Hz acquisition architecture
- [x] Piezoelectric signal filtering
- [x] Slip magnitude calculation
- [x] Piezoresistive signal handling
- [x] Live plotting
- [x] CSV logging
- [x] Raspberry Pi Pico MicroPython firmware
- [x] USB serial communication
- [x] ROS2 Pico bridge
- [x] `/tactile/raw`
- [x] `/tactile/slip_magnitude`
- [x] `/tactile/force`
- [x] Slip detection
- [x] `/tactile/slip_detected`
- [x] Adaptive target-force logic
- [x] `/tactile/target_force`
- [x] Simulation-to-real-hardware abstraction
- [x] MCP3208 SPI firmware
- [x] Dual MCP3208 Chip Select architecture
- [x] Complete simulated ROS2 pipeline

## Waiting for Physical Hardware

- [ ] Physical PCB
- [ ] Physical piezoelectric sensors
- [ ] Physical piezoresistive sensors
- [ ] Verify real MCP3208 measurements
- [ ] Verify all 12 physical channels
- [ ] Characterize piezoelectric sensor response
- [ ] Calibrate piezoresistive sensors
- [ ] Convert `/tactile/force` to Newtons
- [ ] Determine real contact threshold
- [ ] Determine real slip thresholds
- [ ] Determine safe force limits
- [ ] Characterize robotic hand actuator response

## Future Development

- [ ] Implement force controller
- [ ] Connect target force to physical actuators
- [ ] Tune closed-loop grasp control
- [ ] Validate slip recovery experimentally
- [ ] Isaac Sim tactile integration
- [ ] ROS2 launch file for complete tactile stack
- [ ] Optional automatic hardware/simulation selection
- [ ] Custom ROS2 tactile message types if required
- [ ] System-level validation