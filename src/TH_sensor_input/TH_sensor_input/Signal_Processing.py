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


        # ROB5 hand_ui CHANGE: Notch Filters
        # The piezo inputs pick up 50 Hz hum from the mains (and its harmonics)
        # with an amplitude of several hundred ADC counts. That is inside the
        # 10-80 Hz band above, so before this change most of slip_magnitude
        # was hum. A notch removes only a narrow band around each frequency
        # and leaves the rest of the signal alone.
        # Harmonics at or above the Nyquist frequency (sample_rate / 2) are
        # skipped; at 250 Hz, 150 Hz folds onto 100 Hz, which is notched anyway.

        self.notch_frequencies = [
            frequency
            for frequency in (50.0, 100.0, 150.0)
            if frequency < 0.5 * sample_rate
        ]

        # Q = centre frequency / width. Q 5 at 250 Hz: 50 Hz is removed,
        # 48 / 52 Hz are halved, 40 / 60 Hz pass at ~94 %, 30 / 70 Hz at ~98 %
        self.notch_q = 5.0

        self.notch_coefficients = [
            self.notch_filter_coefficients(frequency, self.notch_q)
            for frequency in self.notch_frequencies
        ]


        # ROB5 hand_ui CHANGE: Clip Detection
        # When the ADC hits 0 or 4095 the true signal is unknown, so the slip
        # value is not trustworthy (e.g. a human finger on the piezo). The
        # flag stays on for clip_hold_seconds after the last clipped sample.

        self.clip_low = 10
        self.clip_high = 4085
        self.clip_hold_seconds = 0.2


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

        self.notch_state = {}        # ROB5 hand_ui CHANGE
        self.clip_hold = {}          # ROB5 hand_ui CHANGE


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

                # ROB5 hand_ui CHANGE
                self.notch_state[
                    sensor_name
                ] = None

                self.clip_hold[
                    sensor_name
                ] = 0


        # FSR Calibration

        # ROB5: load cell calibration 24-11-2026, rubber on (index FSR),
        # power fit of tests 1-4 (32 points): F = 5.38e-3 * ADC^0.740 N (±0.26 N)
        self.fsr_calibration = [
            (0.0, 0.0),
            (250.0, 0.321),
            (500.0, 0.536),
            (750.0, 0.723),
            (1000.0, 0.895),
            (1250.0, 1.056),
            (1500.0, 1.209),
            (1750.0, 1.355),
            (2000.0, 1.495),
            (2250.0, 1.632),
            (2500.0, 1.764),
            (2750.0, 1.893),
        ]


    # ROB5 hand_ui CHANGE: Notch Filter

    def notch_filter_coefficients(self, frequency, q):

        # Standard second-order (biquad) notch
        # Gain 0 at the frequency, ~1 away from it.

        w0 = 2.0 * math.pi * frequency / self.sample_rate
        alpha = math.sin(w0) / (2.0 * q)
        cos_w0 = math.cos(w0)

        a0 = 1.0 + alpha

        b0 = 1.0 / a0
        b1 = -2.0 * cos_w0 / a0
        b2 = 1.0 / a0
        a1 = -2.0 * cos_w0 / a0
        a2 = (1.0 - alpha) / a0

        return (b0, b1, b2, a1, a2)


    def apply_notch_filters(self, sensor_name, value):

        states = self.notch_state[sensor_name]

        # First sample: start every filter as if the input had always been
        # this value (a notch passes DC unchanged), so there is no startup jump

        if states is None:

            states = [
                [value, value, value, value]
                for _ in self.notch_coefficients
            ]

            self.notch_state[sensor_name] = states


        for (b0, b1, b2, a1, a2), state in zip(
            self.notch_coefficients,
            states
        ):

            x1, x2, y1, y2 = state

            output = (
                b0 * value
                + b1 * x1
                + b2 * x2
                - a1 * y1
                - a2 * y2
            )

            state[0] = value
            state[1] = x1
            state[2] = output
            state[3] = y1

            value = output


        return value


    def update_clip_flag(self, sensor_name, raw_value):

        if (
            raw_value <= self.clip_low
            or raw_value >= self.clip_high
        ):

            self.clip_hold[sensor_name] = int(
                self.clip_hold_seconds
                * self.sample_rate
            )

        elif self.clip_hold[sensor_name] > 0:

            self.clip_hold[sensor_name] -= 1


        return self.clip_hold[sensor_name] > 0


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


        # ROB5 hand_ui CHANGE: clip flag from the raw value, then remove the
        # mains noise. Everything below works on filtered_value instead of
        # raw_value (the high-pass filter used raw_value before).

        clipped = self.update_clip_flag(
            sensor_name,
            raw_value
        )

        filtered_value = self.apply_notch_filters(
            sensor_name,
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
            ] = filtered_value


            return {
                "raw": raw_value,
                "bandpass": 0.0,
                "slip_magnitude": 0.0,
                "clipped": clipped
            }


        # High Pass Filter

        high_pass = (
            self.hp_alpha
            * (
                self.previous_hp[
                    sensor_name
                ]
                + filtered_value
                - self.previous_input[
                    sensor_name
                ]
            )
        )


        self.previous_input[
            sensor_name
        ] = filtered_value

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
                "slip_magnitude": 0.0,
                "clipped": clipped
            }


        # Idle Calibration

        if not self.calibration_complete[
            sensor_name
        ]:

            # ROB5 hand_ui CHANGE: a clipped sample is not idle noise,
            # so it is not used for the noise floor
            if clipped:

                return {
                    "raw": raw_value,
                    "bandpass": band_pass,
                    "slip_magnitude": 0.0,
                    "clipped": clipped
                }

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
                "slip_magnitude": 0.0,
                "clipped": clipped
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
            "slip_magnitude": corrected_slip,
            "clipped": clipped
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