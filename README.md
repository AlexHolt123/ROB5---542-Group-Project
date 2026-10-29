Loading older messages…
It works the slip_magnitude and force stays at 334 hz

Perfect — then that fix is validated.

You now have the intended separation:
/tactile/raw ~334 Hz
        ↓
Signal Processing ~334 Hz
        ↓
/tactile/slip_magnitude ~334 Hz
/tactile/force ~334 Hz
        ↓
Grasp Control

while plotting runs independently at a much slower rate and no longer blocks the tactile pipeline.

That also means:

    the slip filter now reacts at the expected speed
    force updates stay real-time enough for the controller
    CSV logging is fast enough to remain in the processing node
    the plotting node can lag or redraw slowly without affecting control
    using 334 Hz as the processing sample rate is now consistent with the measured system rate

So this issue is fully resolved. The system architecture is in a much better state now.

The next logical step is updating the README with the latest 10-sensor layout, neighbor-based slip coupling, learned minimum behavior, and the new split between processing and plotting.
User attachment
Before we do README it their a way to make this more stationary or? I am not touching the sensors

Yes. The plot shows normal idle noise, but the five sensors have noticeably different idle levels:

    Thumb roughly 8–10
    Index roughly 12–15
    Middle roughly 11–13
    Ring roughly 6–8
    Pinky roughly 14–18

I would not smooth them more with another low-pass filter, because we just fixed the problem where excessive signal persistence delayed slip release.

A better solution is to give each piezo sensor its own idle noise baseline and subtract it:
Measured envelope = 16
Idle baseline     = 14
Clean slip        = 2

instead of treating 16 as the slip magnitude.

The ideal idle plot would then look more like:
Thumb   0–2
Index   0–2
Middle  0–2
Ring    0–2
Pinky   0–2

while an actual slip could still become something like:
0 → 8 → 25 → 60 → 100
Best way for your system

At startup, while the hand is untouched, collect perhaps 2 seconds of data and calculate the average idle envelope separately for every piezo:
self.noise_floor = {
    "ElecThumb_0": 0.0,
    "ElecIndex_1": 0.0,
    "ElecMiddle_2": 0.0,
    "ElecRing_3": 0.0,
    "ElecPinky_4": 0.0
}

Then after calculating your normal envelope:
slip_magnitude = (
    self.envelope[sensor_name]
    + self.envelope_alpha
    * (rectified - self.envelope[sensor_name])
)

self.envelope[sensor_name] = slip_magnitude

you calculate:
corrected_slip = max(
    0.0,
    slip_magnitude - self.noise_floor[sensor_name]
)

and publish:
return {
    "raw": raw_value,
    "bandpass": band_pass,
    "slip_magnitude": corrected_slip
}

I would also add a small deadband, for example:
if corrected_slip < 2.0:
    corrected_slip = 0.0

That would make the stationary signal much cleaner without adding any additional delay.
One important consequence

Your current thresholds:
slip_on_threshold = 30.0
slip_off_threshold = 15.0

were established using the uncorrected signal.

If Index normally sits around 13, for example:
Old slip reading:        40
Index idle baseline:    -13
                         ---
Corrected slip:           27

So after baseline subtraction we would need to characterize the sensors again and probably lower the thresholds.

That's completely fine and actually better, because then thresholds represent movement above sensor noise rather than:
noise + movement
What I'd recommend

Let's implement:
Bandpass
   ↓
Absolute value
   ↓
6 Hz envelope
   ↓
Per-sensor idle baseline subtraction
   ↓
Small ~2-unit deadband
   ↓
Slip magnitude

I think that's preferable to trying to make the existing 6 Hz envelope smoother. It will make the idle signals both closer to zero and more consistent between the five sensors, without bringing back the slow slip-release problem we just solved.
Great lets do it

Great. Replace your current Signal_Processing.py with this version. It keeps your existing filters but adds 0.5 s settling + 2 s idle calibration + per-sensor baseline subtraction + a 2-unit deadband.
                "raw": raw_value,
                        sensor_name
                    ]
                )


                self.calibration_complete[
                    sensor_name
                ] = True


                print(
                    f"{sensor_name} "
                    f"noise floor calibrated: "
                    f"{self.noise_floor[sensor_name]:.2f}"
                )


            return {
                "raw": raw_value,
                "bandpass": band_pass,
                "slip_magnitude": 0.0
            }


        # Baseline Subtraction

        corrected_slip = max(
            0.0,
            envelope_value
            - self.noise_floor[
                sensor_name
            ]
        )


        # Noise Deadband

        if (
            corrected_slip
            < self.noise_deadband
        ):

            corrected_slip = 0.0


        return {
            "raw": raw_value,
            "bandpass": band_pass,
            "slip_magnitude": corrected_slip
        }


    # Piezoresistive Processing

    def process_resistive(
        self,
        raw_value
    ):

        raw_value = float(
            raw_value
        )


        force_newtons = (
            self.adc_to_force(
                raw_value
            )
        )


        return {
            "raw": raw_value,

When you start the processing node, don't touch the piezo sensors for the first ~2.5 seconds.

You should then see five lines similar to:
ElecThumb_0 noise floor calibrated: 8.72
ElecIndex_1 noise floor calibrated: 13.21
ElecMiddle_2 noise floor calibrated: 12.04
ElecRing_3 noise floor calibrated: 6.91
ElecPinky_4 noise floor calibrated: 15.86

Those numbers should roughly match the offsets we saw in your plot.

After that, your idle plot should ideally change from something like:
Thumb      8–10
Index     12–15
Middle    11–13
Ring       6–8
Pinky     14–18

to something closer to:
Thumb     0–2
Index     0–2
Middle    0–2
Ring      0–2
Pinky     0–2

with occasional small peaks above that from actual electrical/mechanical noise.

Then test actual rubbing/slip again. Don't change the 30 / 15 slip thresholds yet. First I want to see what your corrected idle signal and a normal slip event look like, because baseline subtraction changes the scale enough that we should choose the new thresholds from real measurements rather than guess them.
It works, now we can fully update the README

Done. I fully rebuilt the README around the current system state, including:

    10-sensor / five-finger architecture
    measured ~334 Hz processing rate
    separate tactile_plotting_node
    startup piezo noise-floor calibration and deadband
    neighbor-based slip coupling
    three-pass grasp-control structure
    learned minimum force behavior
    current FSR calibration
    force-controller status
    updated ROS2 topics and run commands
    current validation results
    actuator integration as the main remaining step
    updated development checklist

README.mdDocument
Tactile Sensing and Adaptive Grasp Control System

This project implements a ROS2-based tactile sensing and adaptive grasp-control system for a robotic hand intended for cable manipulation and other deformable linear object (DLO) tasks.

The current prototype combines:

    5 piezoelectric tactile sensors for slip and vibration detection
    5 piezoresistive FSR sensors for contact and force measurement
    2 × MCP3208 12-bit ADCs
    Raspberry Pi Pico H running MicroPython
    ROS2 Jazzy on Ubuntu Linux
    Piezoelectric band-pass and envelope processing
    Per-sensor startup noise-floor calibration
    FSR ADC-to-Newton calibration
    Contact and slip hysteresis
    Neighbor-based slip-to-force coupling
    Adaptive target-force control
    Learned minimum gripping force
    Proportional force-error control
    Normalized actuator-command generation
    CSV logging
    Independent live plotting

The complete tactile acquisition and software control chain has been implemented and tested for all five fingers.

The remaining hardware-dependent step is the physical actuator interface. The robotic hand actuators are not yet integrated, so /tactile/actuator_command is currently generated and validated in software but is not yet connected to the physical hand.
1. Current System Status
Implemented And Tested

    10 physical tactile sensors
    5 piezoelectric channels
    5 piezoresistive FSR channels
    Thumb-to-Pinky sensor mapping
    Dual MCP3208 acquisition
    Raspberry Pi Pico MicroPython firmware
    USB serial transport
    ROS2 Pico bridge
    Raw tactile publication
    Piezoelectric filtering
    Per-sensor idle-noise calibration
    Slip-magnitude generation
    FSR force conversion to Newtons
    Contact detection
    Slip hysteresis
    Neighbor-based slip propagation
    Adaptive target-force increase and decrease
    Learned minimum gripping force
    Five-finger force-error controller
    Output saturation and deadband
    Input watchdog
    CSV logging
    Separate live-plotting process
    End-to-end tactile processing at approximately 334 Hz

Pending Hardware Work

    Install and characterize the robotic hand actuators
    Implement the physical actuator interface
    Close the physical force-feedback loop
    Tune the force controller with the real actuators
    Determine validated mechanical safety limits
    Perform final cable-manipulation experiments

2. System Architecture

The current architecture is:
                  Tactile Hardware

      Piezoelectric Sensors       FSR Sensors
          Thumb–Pinky            Thumb–Pinky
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
                         Future Actuator Interface
                                     │
                                     ▼
                               Robotic Hand

Live plotting is intentionally separated from this control-critical path:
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

This separation prevents plotting from reducing the tactile-processing frequency.
3. ROS2 Packages And Nodes

The project currently contains three primary ROS2 packages.
TH_raspberry_pi

Responsible for communication between the Raspberry Pi Pico and ROS2.

Main node:
pico_serial_node

Responsibilities:

    Open /dev/ttyACM0
    Read Pico serial packets
    Parse complete 10-sensor scans
    Check sequence numbers for packet loss
    Publish raw tactile ADC values

Subscribed topics:
None

Published topics:
/tactile/raw
TH_sensor_input

Responsible for converting raw tactile measurements into physical force and processed slip information.
tactile_processing_node

Responsibilities:

    Receive /tactile/raw
    Convert the 10-value array into named sensors
    Process the five piezoelectric channels
    Perform startup idle-noise calibration
    Convert FSR ADC values to Newtons
    Publish slip magnitude
    Publish measured force
    Write CSV logs

Subscribed topic:
/tactile/raw

Published topics:
/tactile/slip_magnitude
/tactile/force
tactile_plotting_node

Responsibilities:

    Subscribe to the already processed tactile topics
    Store the most recent values
    Update Matplotlib at a human-readable rate
    Avoid blocking the tactile-processing callback

Subscribed topics:
/tactile/raw
/tactile/slip_magnitude
/tactile/force

The plotting node is optional and is not required for control.
TH_tactile_control

Responsible for adaptive gripping-force generation and software force control.

Current nodes:
grasp_control_node
force_controller_node
grasp_control_node

Responsibilities:

    Detect FSR contact using hysteresis
    Detect piezoelectric slip using hysteresis
    Propagate slip information to neighboring force fingers
    Increase target force while relevant slip is active
    Reduce target force after slip stops
    Learn a minimum stable gripping force
    Reset force-state variables after contact loss
    Publish the desired force for every finger

Subscribed topics:
/tactile/force
/tactile/slip_magnitude

Published topics:
/tactile/slip_detected
/tactile/target_force
force_controller_node

Responsibilities:

    Calculate force error
    Apply proportional force control
    Apply a force deadband
    Saturate the command to [-1, +1]
    Stop output when input data becomes stale
    Publish normalized commands for the future actuator interface

Subscribed topics:
/tactile/target_force
/tactile/force

Published topics:
/tactile/force_error
/tactile/actuator_command
4. Sensor Configuration

The current robotic hand uses 10 tactile sensors.

There are no palm sensors in the current design.
Raw Array Index	Sensor Name	Type	Finger
0	ElecThumb_0	Piezoelectric	Thumb
1	ElecIndex_1	Piezoelectric	Index
2	ElecMiddle_2	Piezoelectric	Middle
3	ElecRing_3	Piezoelectric	Ring
4	ElecPinky_4	Piezoelectric	Pinky
5	ResisThumb_5	Piezoresistive	Thumb
6	ResisIndex_6	Piezoresistive	Index
7	ResisMiddle_7	Piezoresistive	Middle
8	ResisRing_8	Piezoresistive	Ring
9	ResisPinky_9	Piezoresistive	Pinky

The mapping is stored in:
TH_sensor_input/TH_sensor_input/Sensor_Config.py

For all processed five-finger topics, the fixed order is:
0 Thumb
1 Index
2 Middle
3 Ring
4 Pinky

Index 0 is therefore the Thumb. There must be no old palm-specific conditions such as i == 0 or i > 0 in the five-finger controllers.
5. MCP3208 Channel Mapping

Both MCP3208 ADCs use the same physical finger mapping.
Piezoelectric MCP3208
CH0 -> unused
CH1 -> Thumb
CH2 -> Index
CH3 -> Middle
CH4 -> Ring
CH5 -> Pinky
CH6 -> unused
CH7 -> unused
FSR MCP3208
CH0 -> unused
CH1 -> Thumb
CH2 -> Index
CH3 -> Middle
CH4 -> Ring
CH5 -> Pinky
CH6 -> unused
CH7 -> unused

All 10 physical channels have been tested and verified.
6. Raspberry Pi Pico And MCP3208 Wiring

The project uses SPI0 on the Raspberry Pi Pico.
Signal	Pico GPIO	Pico Physical Pin	MCP3208 Pin
SCK	GP18	24	13
MOSI	GP19	25	11
MISO	GP16	21	12
CS FSR	GP17	22	10
CS Piezo	GP20	26	10

The ADCs share:
SCK
MOSI
MISO

and use separate Chip Select signals:
GP17 -> FSR MCP3208
GP20 -> Piezo MCP3208

The MCP3208 ADCs are powered and referenced using 3.3 V.

Example MicroPython SPI configuration:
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
7. MCP3208 Read Function

The MCP3208 is a 12-bit ADC and therefore produces values from:
0 ... 4095

The firmware uses a function of the following form:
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
8. Pico Firmware And Sensor Scan

The Pico firmware is located at approximately:
src/
└── TH_raspberry_pi/
    └── TH_raspberry_pi/
        └── raspberry_pi_firmware/
            └── main.py

The real-hardware scan reads CH1–CH5 from both ADCs.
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

The returned order is therefore:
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

The firmware was originally configured around a 500 scans/s target. The measured ROS2 data rate of the current complete system is approximately 334 Hz, so the host-side signal-processing filters are now configured using the measured rate rather than assuming 500 Hz.
9. USB Serial Packet Format

The Pico sends one complete tactile scan per line.

Format:
DATA,<sequence>,<sensor0>,<sensor1>,...,<sensor9>

The packet contains 12 comma-separated fields:
DATA
+
sequence number
+
10 sensor values

The sensor order is:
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

The sequence number allows pico_serial_node to detect missing packets.

Example:
DATA,100,...
DATA,101,...
DATA,103,...

indicates that packet 102 was missed.

Only one program should access /dev/ttyACM0 at a time.
10. Measured Data Rates

The actual rates were measured using:
ros2 topic hz /tactile/raw
ros2 topic hz /tactile/slip_magnitude
ros2 topic hz /tactile/force

Current measured behavior is approximately:
/tactile/raw             ~334 Hz
/tactile/slip_magnitude  ~334 Hz
/tactile/force           ~334 Hz

These rates remain approximately 334 Hz with the independent plotting node running.

The signal-processing class is therefore currently configured with:
sample_rate = 334.0

If the measured raw rate changes significantly, the configured processing sample rate should be updated because the digital filter coefficients depend on the actual update frequency.
11. Why Plotting Is A Separate Node

Originally, CSV logging and Matplotlib plotting were both executed synchronously inside sensor_callback().

With plotting enabled, the observed rates were approximately:
/tactile/raw             ~332 Hz
/tactile/slip_magnitude  ~5.7 Hz

The filters were designed using a much higher sample rate, so updating them at only approximately 5.7 Hz caused the slip envelope to decay extremely slowly.

A physical slip event could stop, while the software continued reporting slip for several seconds. During that time the adaptive controller continued increasing the target force toward the 6 N limit.

After removing plotting from the processing callback:
/tactile/raw             ~334 Hz
/tactile/slip_magnitude  ~334 Hz

The solution was therefore to separate plotting into tactile_plotting_node.

The control-critical processing path remains fast while Matplotlib runs independently at approximately 10 Hz.

CSV logging remains in tactile_processing_node because testing showed that logging alone does not reduce the processed-topic rate from approximately 334 Hz.
12. Piezoelectric Signal Processing

The piezoelectric sensors are used to detect dynamic events such as:

    cable slip
    vibration
    rubbing
    contact motion
    transient mechanical events

The current signal-processing chain is:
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

Current filter settings:
Processing sample rate: 334 Hz
High-pass cutoff:         10 Hz
Low-pass cutoff:          80 Hz
Envelope cutoff:           6 Hz

Each piezoelectric sensor has independent filter state.

The high-pass filter removes DC offsets between physical channels, while the envelope produces a positive slip-related magnitude from the dynamic signal.
13. Per-Sensor Startup Noise Calibration

The five piezoelectric channels do not have identical idle noise levels.

Before baseline correction, stationary processed values could differ noticeably between fingers. This is undesirable because a single slip threshold should preferably describe dynamic motion above each sensor's own noise floor.

The processing system therefore performs a startup calibration for every piezoelectric sensor.

Current startup sequence:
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

Total startup calibration time is approximately:
2.5 s

The sensors should remain untouched during this period.

During warmup and calibration, published slip magnitude is held at zero so startup transients cannot trigger the grasp controller.

For each piezo sensor:
corrected_slip = max(0, envelope - noise_floor)

Then:
if corrected_slip < 2:
    corrected_slip = 0

This makes stationary output much closer to zero without introducing additional low-pass delay.

A typical startup terminal message is:
ElecThumb_0 noise floor calibrated: ...
ElecIndex_1 noise floor calibrated: ...
ElecMiddle_2 noise floor calibrated: ...
ElecRing_3 noise floor calibrated: ...
ElecPinky_4 noise floor calibrated: ...

The calculated noise floors are specific to the current startup session.
14. Slip Detection Hysteresis

The grasp controller currently uses:
Slip ON  = 30
Slip OFF = 15

Slip starts when:
slip_magnitude >= 30

and remains active until:
slip_magnitude <= 15

This hysteresis prevents repeated toggling around a single threshold.

The thresholds are currently retained from the prototype tests. Because per-sensor idle-baseline subtraction has now been added, the final threshold values should be revalidated experimentally with representative cable-slip events before final system validation.

The important requirement is that threshold tuning must be based on the corrected /tactile/slip_magnitude, not on raw ADC values.
15. FSR Signal Processing

The five FSR channels measure static contact force.

The processing chain is:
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

Therefore:
/tactile/raw

contains raw ADC measurements, while:
/tactile/force

contains force values in Newtons.
16. FSR Calibration

The calibration was performed using:

    the FSR sensor
    rubber glove/finger material
    the current 3D-printed force-transfer piece
    known masses

The current calibration table is:
ADC	Force [N]
0.0	0.000
817.0	1.246
1300.0	1.550
1887.4	1.766
2370.0	2.040
3140.0	3.041
3333.3	4.022
3535.0	4.983
3694.7	6.082
3713.3	7.043

Piecewise linear interpolation is used between the calibration points.

Values above the highest calibrated ADC point are clamped to the maximum calibrated force.

The FSR response becomes strongly nonlinear and compressed at higher forces. Above approximately 6 N, the useful force resolution is poor compared with the lower-force range.

The current software therefore limits adaptive target force to:
6.0 N

This is a prototype control limit based primarily on the useful FSR measurement range. It is not yet a validated mechanical safety limit for the robotic hand.
17. FSR Creep And Validation

The FSRs exhibit creep under sustained load.

Calibration measurements were generally evaluated approximately 10 seconds after load application.

Example validation measurements:
Known load:     approximately 180 g
Expected force: approximately 1.77 N
Measured:       approximately 1.75 N immediately
                approximately 1.92 N after 10 s

and:
Known load:     approximately 310 g
Expected force: approximately 3.04 N
Measured:       approximately 2.95 N immediately
                approximately 3.00 N after 10 s

The current calibration was established using one sensor/mechanical configuration and is applied to all five FSR channels.

For final quantitative force validation, individual finger calibration should be considered because both sensor variation and finger mechanics can change the ADC-to-force relationship.
18. Contact Detection

Contact is detected independently for every FSR channel using hysteresis.

Current thresholds:
Contact ON  = 0.80 N
Contact OFF = 0.40 N

A finger enters contact when:
force >= 0.80 N

Once contact is active, it remains active until:
force <= approximately 0.40 N

On new contact, the controller initializes:
contact_reference_force = measured force
learned_min_force       = measured force
target_force            = measured force

On contact loss, that force finger resets:
contact_detected
control_slip_active
searching_minimum
contact_reference_force
learned_min_force
target_force

The piezo slip state is handled separately because a piezo sensor can legitimately affect a neighboring FSR contact.
19. Neighbor-Based Slip Coupling

The current controller no longer assumes that the piezoelectric slip sensor and active FSR must be on the same finger.

This is important for cable manipulation. For example, a cable may be pinched between the Thumb and Index while the strongest slip signal occurs on one finger and the useful force measurement occurs on the other.

The physical finger relationship is represented as a local chain:
Thumb ↔ Index ↔ Middle ↔ Ring ↔ Pinky

The current neighbor map is:
neighbors = {
    0: [0, 1],
    1: [0, 1, 2],
    2: [1, 2, 3],
    3: [2, 3, 4],
    4: [3, 4]
}

A piezo sensor can therefore influence its own force finger and its immediate neighbors.

Examples:
Thumb piezo slip
-> Thumb and/or Index FSR contacts may react
Index piezo slip
-> Thumb, Index and/or Middle FSR contacts may react
Middle piezo slip
-> Index, Middle and/or Ring FSR contacts may react

A target force is only changed if that FSR finger currently has physical contact.

Therefore:
Thumb piezo detects slip
Index FSR has contact
Thumb FSR has no contact

results in:
Index target force increases
Thumb target force remains 0

This behavior has been tested successfully across all five fingers.
20. Slip State Versus Force-Control State

Two different concepts are intentionally maintained.
Per-Piezo Slip State

/tactile/slip_detected describes which physical piezoelectric sensor currently detects slip.

Example:
[1, 0, 0, 0, 0]

means the Thumb piezo sensor detects slip.
Per-Force-Finger Relevant Slip

Internally, every active force finger determines whether any piezo sensor in its neighbor list is currently reporting slip.

For example, the Index force finger considers:
Thumb piezo
Index piezo
Middle piezo

If any of these detect slip while the Index FSR is in contact, the Index target force may increase.

This prevents multiple active piezo sensors from applying multiple target increments during the same controller cycle. The force finger only needs a boolean answer to:
"Is relevant local slip active?"
21. Three-Pass Grasp Controller

The neighbor architecture is implemented using three logical passes.
Pass 1 - Contact State

Update contact detection for all five FSR fingers first.

This ensures the controller knows which force channels are physically participating in the grasp before interpreting slip.
Pass 2 - Piezo Slip State

Update slip hysteresis for all five piezo sensors.

A piezo slip signal is only kept active if at least one force contact exists in that piezo sensor's local neighbor set.

This prevents residual piezo vibration after releasing an object from creating new target forces when no relevant contact exists.
Pass 3 - Force Adaptation

For every force finger with active FSR contact:

    find active slip sensors in its local neighbor set
    increase target force if relevant slip exists
    stop increasing when all relevant slip clears
    later reduce target force toward the learned minimum
    update the learned minimum if slip returns while searching downward

This structure separates:
Where slip is detected

from:
Which fingers are physically applying force
22. Adaptive Target-Force Controller

The adaptive grasp controller answers:
"What force should each active finger attempt to apply?"

It does not directly command motor voltage, current, velocity or position.

Current parameters:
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

The general behavior is:
FSR Contact
    │
    ▼
Initialize target force
    │
    ▼
Relevant local slip?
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

Target-force increases are based on the current target force, not on the instantaneous measured force.
23. Contact Reference Force

For every active force finger:
contact_reference_force

stores the measured FSR force at initial contact.

It is useful as a record of the starting grasp condition but is not continuously updated as the target changes.
24. Learned Minimum Force

For every active force finger:
learned_min_force

stores the current estimate of the lowest stable gripping force for the present grasp.

The learned minimum belongs to the FSR/force finger, not to the piezo sensor that detected slip.

Example:
Index target is being reduced
Thumb piezo detects slip
Index FSR is active
Index target at slip = 1.60 N
Learning margin      = 0.10 N

Then the Index finger can learn:
Index learned minimum = 1.70 N

The Thumb learned minimum is not changed merely because the Thumb piezo detected the slip.

The update is only performed when slip returns while that force finger is actively searching downward for the minimum stable force.

Random slip while the controller is not reducing does not automatically redefine the minimum.

On FSR contact loss, that finger's learned minimum is reset to zero so a new object starts a new learning process.
25. Slip Release Response

A previous version of the system showed several seconds of apparent slip after physical slip had already stopped.

The root cause was not the adaptive grasp controller. It was the processing frequency being reduced to approximately 5.7 Hz by synchronous Matplotlib plotting.

After separating plotting from the processing node, the slip magnitude updates at approximately 334 Hz and the slip state clears quickly after physical motion stops.

This prevents unnecessary target-force increases toward the 6 N limit after a cable has already stabilized.

The corrected architecture therefore preserves the fast tactile processing path and avoids using additional heavy smoothing to hide the problem.
26. Force Controller

The software force controller answers:
"What correction is required to move measured force toward target force?"

For each finger:
force_error = target_force - measured_force

The current controller is proportional:
command = Kp × force_error

Current gain:
Kp = 0.40

The normalized command means:
+1.0 = maximum correction toward increased grip force
 0.0 = hold / no correction
-1.0 = maximum correction toward reduced grip force

The result is saturated to:
-1.0 ... +1.0
27. Force Deadband

Current force deadband:
±0.05 N

If the absolute force error is inside this range, the controller publishes zero correction.

Example:
Target   = 3.00 N
Measured = 2.98 N
Error    = +0.02 N
Command  = 0.00

The final deadband should be retuned after the physical actuator dynamics are known.
28. Force Controller Watchdog

The force controller contains a stale-data watchdog.

Current timeout:
0.25 s

If target-force data or measured-force data becomes stale, the controller forces the actuator command to:
0.0

This prevents continued output based on outdated tactile information.

Additional hardware-level safety behavior will be required when actuators are integrated.
29. Force Controller Validation

The following software behavior has been verified for all five fingers:

    five force-error values are published in the correct order
    five actuator commands are published in the correct order
    positive force error gives positive correction
    negative force error gives negative correction
    small errors inside the deadband produce zero correction
    commands are limited to [-1, +1]
    target-force changes from the adaptive grasp controller are followed
    learned-minimum changes are followed
    contact loss results in a zero target
    Thumb at array index 0 behaves like every other finger

Therefore:
Step 9A - Software Force Controller
Status: Implemented And Tested
30. Future Step 9B - Physical Actuator Interface

The remaining control layer is:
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

Before implementing this layer, the actual actuator system must be characterized.

Required information includes:

    actuator model
    command interface
    position, velocity, torque or current mode
    valid command range
    closing/opening direction convention
    gear ratio
    mechanical travel limits
    available actuator feedback
    safe current/torque/position limits
    startup behavior
    emergency-stop behavior

The normalized command must not be connected directly to unknown actuator hardware without this characterization.
31. ROS2 Topics
/tactile/raw

Type:
std_msgs/msg/Int32MultiArray

Values:
10

Order:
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

Units:
Raw MCP3208 ADC counts

Observed rate:
approximately 334 Hz
/tactile/slip_magnitude

Type:
std_msgs/msg/Float32MultiArray

Values:
5

Order:
Thumb
Index
Middle
Ring
Pinky

Contains baseline-corrected processed piezoelectric slip magnitude.

Observed rate:
approximately 334 Hz
/tactile/force

Type:
std_msgs/msg/Float32MultiArray

Values:
5

Order:
Thumb
Index
Middle
Ring
Pinky

Units:
Newtons

Observed rate:
approximately 334 Hz
/tactile/slip_detected

Type:
std_msgs/msg/Int32MultiArray

Values:
5

Order:
Thumb
Index
Middle
Ring
Pinky

This topic represents the physical piezoelectric slip state of each finger.

Example:
[0, 1, 0, 0, 0]

means the Index piezo sensor currently detects slip.

The adaptive force controller may use this slip state to modify a neighboring active FSR finger.
/tactile/target_force

Type:
std_msgs/msg/Float32MultiArray

Values:
5

Units:
Newtons

Order:
Thumb
Index
Middle
Ring
Pinky

This is the desired force for every force finger after contact, slip and learned-minimum logic.
/tactile/force_error

Type:
std_msgs/msg/Float32MultiArray

Values:
5

Units:
Newtons

Definition:
target_force - measured_force
/tactile/actuator_command

Type:
std_msgs/msg/Float32MultiArray

Values:
5

Range:
-1.0 ... +1.0

The topic is currently a software output and is not yet connected to physical actuators.
32. CSV Logging

CSV logging remains inside tactile_processing_node.

Current log location:
logs/sensor_log.csv

The logger records information such as:

    elapsed time
    raw tactile values
    filtered piezoelectric values
    processed slip magnitude
    FSR ADC values
    processed force in Newtons

Testing confirmed that CSV logging alone does not reduce the tactile-processing output rate from approximately 334 Hz.
33. Live Plotting

Live plotting is handled by:
tactile_plotting_node

rather than by tactile_processing_node.

The plotting process subscribes to the latest ROS2 sensor topics and updates the GUI at approximately:
10 Hz

The plot rate is intentionally much lower than the tactile-processing rate.

This allows Matplotlib to be slow without slowing the control pipeline.

Typical displayed data includes:
Raw Piezoelectric Signals
Processed Slip Magnitude
Raw Piezoresistive Signals

The control system must never depend on Matplotlib being open.
34. Development Environment

Current development environment:
Ubuntu Linux
ROS2 Jazzy
Python 3
MicroPython on Raspberry Pi Pico H

Useful packages:
sudo apt install python3-serial
sudo apt install micropython-mpremote

If ROS2 is not available in the current shell:
source /opt/ros/jazzy/setup.bash
35. Pico MicroPython Commands

Check the Pico serial device:
ls /dev/ttyACM*

Temporarily run the local firmware:
mpremote connect /dev/ttyACM0 run \
src/TH_raspberry_pi/TH_raspberry_pi/raspberry_pi_firmware/main.py

Copy the firmware permanently to the Pico:
mpremote connect /dev/ttyACM0 fs cp \
src/TH_raspberry_pi/TH_raspberry_pi/raspberry_pi_firmware/main.py \
:main.py

Reset the Pico:
mpremote connect /dev/ttyACM0 reset

List files on the Pico:
mpremote connect /dev/ttyACM0 fs ls

Check which process is using the serial port:
fuser /dev/ttyACM0

Do not leave mpremote connected while pico_serial_node is running.
36. Building The ROS2 Workspace

From the repository root:
cd ~/Desktop/TactileHand/ROB5---542-Group-Project

Source ROS2:
source /opt/ros/jazzy/setup.bash

Build the workspace:
colcon build --symlink-install

Source the workspace:
source install/setup.bash

Build only the sensor-input package:
colcon build \
    --packages-select TH_sensor_input \
    --symlink-install

Build only the tactile-control package:
colcon build \
    --packages-select TH_tactile_control \
    --symlink-install

Generated ROS2 directories should not be committed:
build/
install/
log/
37. Running The Current System

The complete software stack currently uses four required nodes plus one optional plotting node.
Terminal 1 - Pico Bridge
cd ~/Desktop/TactileHand/ROB5---542-Group-Project
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run TH_raspberry_pi pico_serial_node
Terminal 2 - Tactile Processing
cd ~/Desktop/TactileHand/ROB5---542-Group-Project
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run TH_sensor_input tactile_processing_node

Do not touch the piezoelectric sensors during the first approximately 2.5 seconds while idle-noise calibration runs.
Terminal 3 - Adaptive Grasp Controller
cd ~/Desktop/TactileHand/ROB5---542-Group-Project
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run TH_tactile_control grasp_control_node
Terminal 4 - Force Controller
cd ~/Desktop/TactileHand/ROB5---542-Group-Project
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run TH_tactile_control force_controller_node
Terminal 5 - Optional Plotting
cd ~/Desktop/TactileHand/ROB5---542-Group-Project
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run TH_sensor_input tactile_plotting_node

The plotting node is optional and should not change /tactile/slip_magnitude or /tactile/force from their approximately 334 Hz rate.
38. Inspecting ROS2 Topics

List topics:
ros2 topic list

Inspect raw values:
ros2 topic echo /tactile/raw

Measure raw rate:
ros2 topic hz /tactile/raw

Inspect slip magnitude:
ros2 topic echo /tactile/slip_magnitude

Measure processed slip rate:
ros2 topic hz /tactile/slip_magnitude

Inspect force:
ros2 topic echo /tactile/force

Measure force rate:
ros2 topic hz /tactile/force

Inspect slip states:
ros2 topic echo /tactile/slip_detected

Inspect target forces:
ros2 topic echo /tactile/target_force

Inspect force error:
ros2 topic echo /tactile/force_error

Inspect normalized actuator command:
ros2 topic echo /tactile/actuator_command

Expected current rate for the main tactile topics is approximately:
334 Hz

Minor variation is normal.
39. Current Closed-Loop Control Concept

The intended complete physical loop is:
                 Piezoelectric Sensors
                         │
                         ▼
              Corrected Slip Magnitude
                         │
                         ▼
                 Slip Hysteresis
                         │
                         ▼
               Neighbor Mapping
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
              Future Actuator Layer
                         │
                         ▼
                    Robot Finger
                         │
                         ▼
                     Object
                         │
                         ▼
                        FSR
                         │
                         └──── Measured Force Feedback

Everything through Normalized Command has been implemented and tested in software.
40. Software Responsibility Boundaries

The packages and nodes should retain clear responsibilities.
TH_raspberry_pi
"What are the raw ADC measurements?"
TH_sensor_input / tactile_processing_node
"What physical force and slip signals are present?"
TH_sensor_input / tactile_plotting_node
"How can the tactile data be visualized without affecting control?"
TH_tactile_control / grasp_control_node
"What gripping force should each active finger request?"
TH_tactile_control / force_controller_node
"What correction is required to reach that requested force?"
Future actuator interface
"How is the normalized correction converted into a physical actuator command?"

Maintaining these boundaries makes the system easier to test, debug, tune and simulate.
41. Isaac Sim And Future Simulation

The ROS2 architecture can later support simulated tactile data if the simulator publishes the same sensor interface.

The desired abstraction is:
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

A simulated FSR channel can be derived from contact force or pressure.

A simulated piezoelectric slip signal may be derived from dynamic contact quantities such as:

    tangential slip velocity
    vibration
    rapid changes in contact force
    collision impulses

The physical and simulated systems should use the same five-finger ordering.
42. Important Prototype Limitations

The current system is functional, but several values are still prototype parameters rather than final validated constants.

These include:

    slip ON/OFF thresholds after baseline subtraction
    final contact thresholds
    maximum mechanically safe gripping force
    final proportional gain
    final force deadband
    actuator command limits
    individual FSR calibration curves
    long-term drift and temperature effects
    performance across different cable materials and diameters

The current 6 N target-force limit must not be interpreted as a certified safe-force limit.
43. Current Validation Summary

The following behavior has been physically verified:
Acquisition

    all five piezo channels respond
    all five FSR channels respond
    CH1–CH5 mapping is correct on both ADCs
    raw data arrives in the correct 10-value order

Processing

    /tactile/raw runs at approximately 334 Hz
    /tactile/slip_magnitude runs at approximately 334 Hz
    /tactile/force runs at approximately 334 Hz
    plotting no longer reduces the processing rate
    piezo slip release responds quickly after physical motion stops
    per-sensor startup baseline correction reduces idle slip magnitude

Grasp Control

    same-finger slip can increase target force
    neighboring-finger slip can increase an active force finger's target
    fingers without FSR contact do not receive target-force increases
    all five fingers follow the same logic
    contact loss resets the force finger's adaptive state
    learned minimum force updates when slip returns during downward search

Force Control

    positive error gives positive normalized command
    negative error gives negative normalized command
    deadband behavior works
    command saturation works
    watchdog behavior works
    all five channels are supported

44. Current Development Checklist
Completed

    10-sensor tactile architecture
    Palm sensors removed
    Five piezoelectric sensors installed and tested
    Five FSR sensors installed and tested
    Dual MCP3208 acquisition
    Raspberry Pi Pico firmware
    USB serial transport
    ROS2 Pico bridge
    /tactile/raw with 10 values
    Correct CH1–CH5 mapping
    Piezo high-pass filtering
    Piezo low-pass filtering
    Rectification
    Envelope filtering
    Per-sensor startup noise-floor calibration
    Slip deadband
    /tactile/slip_magnitude with 5 values
    FSR ADC-to-Newton conversion
    /tactile/force with 5 values
    CSV logging
    Separate live plotting node
    Processing remains approximately 334 Hz with plotting enabled
    Contact hysteresis
    Slip hysteresis
    Neighbor-based slip coupling
    Thumb ↔ Index ↔ Middle ↔ Ring ↔ Pinky relationship
    Cross-finger slip response validated
    Adaptive target-force increase
    Adaptive target-force reduction
    Learned minimum force
    Contact-loss reset behavior
    /tactile/slip_detected
    /tactile/target_force
    Software force controller
    Force deadband
    Output saturation
    Input watchdog
    /tactile/force_error
    /tactile/actuator_command
    Step 9A software force-control validation

Remaining

    Revalidate final slip thresholds after baseline subtraction
    Install robotic hand actuators
    Characterize actuator interface and limits
    Implement Step 9B actuator interface
    Close physical force-feedback loop
    Tune Kp with real actuator dynamics
    Tune final force deadband
    Determine safe physical grip-force limit
    Consider individual FSR calibration for each finger
    Validate different cable materials and diameters
    Validate neighbor control during real cable manipulation
    Add actuator-level safety handling
    Add emergency-stop behavior
    Add complete ROS2 launch file
    Integrate simulation / Isaac Sim when required
    Perform final system-level validation

45. Current Project State Summary

The project has progressed from simulated tactile values to a working 10-sensor physical tactile system with adaptive software grasp control.

The operational chain is now:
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
                 ▼
       Contact + Slip State
                 │
                 ▼
      Neighbor-Based Coupling
                 │
                 ▼
       Adaptive Target Force
                 │
                 ▼
      Learned Minimum Force
                 │
                 ▼
           Force Error
                 │
                 ▼
      Proportional Controller
                 │
                 ▼
     Normalized Actuator Command

The primary remaining hardware dependency is:
Normalized Actuator Command
            │
            ▼
Physical Actuator Interface
            │
            ▼
Robotic Hand Actuators

Once the actuators are installed, the final physical closed-loop force-control stage can be implemented, tuned and validated.


