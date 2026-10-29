# Converts raw ADC readings into filtered slip and force signals.
import math

from TH_sensor_input.Sensor_Config import SENSORS


class SignalProcessing:

    def __init__(self, sample_rate=334.0):

        self.sample_rate = sample_rate
        self.dt = 1.0 / sample_rate


        # Filter Cutoff

        self.hp_cutoff = 10.0
        self.lp_cutoff = 80.0
        self.envelope_cutoff = 6.0


        hp_rc = (
            1.0
            / (2.0 * math.pi * self.hp_cutoff)
        )

        lp_rc = (
            1.0
            / (2.0 * math.pi * self.lp_cutoff)
        )
 
        envelope_rc = (
            1.0
            / (2.0 * math.pi * self.envelope_cutoff)
        )


        self.hp_alpha = (
            hp_rc
            / (hp_rc + self.dt)
        )

        self.lp_alpha = (
            self.dt
            / (lp_rc + self.dt)
        )

        self.envelope_alpha = (
            self.dt
            / (envelope_rc + self.dt)
        )


        # Piezo Filter State

        self.previous_input = {}
        self.previous_hp = {}
        self.previous_lp = {}
        self.envelope = {}


        # Idle Calibration

        self.warmup_duration = 0.5
        self.calibration_duration = 2.0

        self.warmup_samples = int(
            self.sample_rate
            * self.warmup_duration
        )

        self.calibration_samples = int(
            self.sample_rate
            * self.calibration_duration
        )

        self.noise_deadband = 2.0


        self.samples_seen = {}

        self.noise_sum = {}

        self.noise_count = {}

        self.noise_floor = {}

        self.calibration_complete = {}


        for sensor_id, sensor in SENSORS.items():

            if sensor["type"] == "piezoelectric":

                sensor_name = sensor["name"]

                self.previous_input[
                    sensor_name
                ] = None

                self.previous_hp[
                    sensor_name
                ] = 0.0

                self.previous_lp[
                    sensor_name
                ] = 0.0

                self.envelope[
                    sensor_name
                ] = 0.0


                self.samples_seen[
                    sensor_name
                ] = 0

                self.noise_sum[
                    sensor_name
                ] = 0.0

                self.noise_count[
                    sensor_name
                ] = 0

                self.noise_floor[
                    sensor_name
                ] = 0.0

                self.calibration_complete[
                    sensor_name
                ] = False


        # FSR Calibration

        self.fsr_calibration = [
            (0.0, 0.0),

            # 127 g
            (817.0, 1.24587),

            # 158 g
            (1300.0, 1.54998),

            # 180 g
            (1887.4, 1.76580),

            # 208 g
            (2370.0, 2.04048),

            # 310 g
            (3140.0, 3.04110),

            # 410 g
            (3333.3, 4.02210),

            # 508 g
            (3535.0, 4.98348),

            # 620 g
            (3694.7, 6.08220),

            # 718 g
            (3713.3, 7.04258)
        ]


    # ADC To Force

    def adc_to_force(self, adc_value):

        adc_value = float(adc_value)

        if adc_value <= 0.0:
            return 0.0


        max_adc, max_force = (
            self.fsr_calibration[-1]
        )


        if adc_value >= max_adc:
            return max_force


        # Linear Interpolation

        for i in range(
            len(self.fsr_calibration) - 1
        ):

            adc_low, force_low = (
                self.fsr_calibration[i]
            )

            adc_high, force_high = (
                self.fsr_calibration[i + 1]
            )


            if (
                adc_low
                <= adc_value
                <= adc_high
            ):

                adc_range = (
                    adc_high
                    - adc_low
                )


                if adc_range == 0:
                    return force_low


                fraction = (
                    (adc_value - adc_low)
                    / adc_range
                )


                force = (
                    force_low
                    + fraction
                    * (
                        force_high
                        - force_low
                    )
                )


                return force


        return 0.0


    # Piezoelectric Processing

    def process_piezoelectric(
        self,
        sensor_name,
        raw_value
    ):

        raw_value = float(
            raw_value
        )


        # First Sample

        if (
            self.previous_input[
                sensor_name
            ]
            is None
        ):

            self.previous_input[
                sensor_name
            ] = raw_value


            return {
                "raw": raw_value,
                "bandpass": 0.0,
                "slip_magnitude": 0.0
            }


        # High Pass Filter

        high_pass = (
            self.hp_alpha
            * (
                self.previous_hp[
                    sensor_name
                ]
                + raw_value
                - self.previous_input[
                    sensor_name
                ]
            )
        )


        self.previous_input[
            sensor_name
        ] = raw_value

        self.previous_hp[
            sensor_name
        ] = high_pass


        # Low Pass Filter

        band_pass = (
            self.previous_lp[
                sensor_name
            ]
            + self.lp_alpha
            * (
                high_pass
                - self.previous_lp[
                    sensor_name
                ]
            )
        )


        self.previous_lp[
            sensor_name
        ] = band_pass


        # Absolute Value

        rectified = abs(
            band_pass
        )


        # Envelope Low Pass Filter

        envelope_value = (
            self.envelope[
                sensor_name
            ]
            + self.envelope_alpha
            * (
                rectified
                - self.envelope[
                    sensor_name
                ]
            )
        )


        self.envelope[
            sensor_name
        ] = envelope_value


        # Startup Counter

        self.samples_seen[
            sensor_name
        ] += 1


        # Filter Warmup

        if (
            self.samples_seen[
                sensor_name
            ]
            <= self.warmup_samples
        ):

            return {
                "raw": raw_value,
                "bandpass": band_pass,
                "slip_magnitude": 0.0
            }


        # Idle Calibration

        if not self.calibration_complete[
            sensor_name
        ]:

            self.noise_sum[
                sensor_name
            ] += envelope_value

            self.noise_count[
                sensor_name
            ] += 1


            if (
                self.noise_count[
                    sensor_name
                ]
                >= self.calibration_samples
            ):

                self.noise_floor[
                    sensor_name
                ] = (
                    self.noise_sum[
                        sensor_name
                    ]
                    / self.noise_count[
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
            "force_signal": force_newtons,
            "force_newton": force_newtons
        }


    # Process All Sensors

    def process_all(
        self,
        readings
    ):

        processed = {}


        for sensor_id, sensor in SENSORS.items():

            sensor_name = (
                sensor["name"]
            )

            raw_value = (
                readings[
                    sensor_name
                ]
            )


            if (
                sensor["type"]
                == "piezoelectric"
            ):

                processed[
                    sensor_name
                ] = (
                    self.process_piezoelectric(
                        sensor_name,
                        raw_value
                    )
                )


            elif (
                sensor["type"]
                == "piezoresistive"
            ):

                processed[
                    sensor_name
                ] = (
                    self.process_resistive(
                        raw_value
                    )
                )


        return processed