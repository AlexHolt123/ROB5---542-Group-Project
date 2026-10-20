# Converts raw ADC readings into filtered slip and force signals.
import math

from TH_sensor_input.Sensor_Config import SENSORS


class SignalProcessing:

    def __init__(self, sample_rate=500):

        self.sample_rate = sample_rate
        self.dt = 1.0 / sample_rate

        #Her er vores filter cutoff, har lavet dem ud fra hvad Strahinja sagde.
        self.hp_cutoff = 10  # Hz
        self.lp_cutoff = 80  # Hz
        self.envelope_cutoff = 6  # Hz

        hp_rc = 1.0 / (2 * math.pi * self.hp_cutoff)
        lp_rc = 1.0 / (2 * math.pi * self.lp_cutoff)    
        envelope_rc = 1.0 / (2 * math.pi * self.envelope_cutoff)

        self.hp_alpha = hp_rc / (hp_rc + self.dt)
        self.lp_alpha = self.dt / (lp_rc + self.dt)
        self.envelope_alpha = self.dt / (envelope_rc + self.dt)


        self.previous_input = {}
        self.previous_hp = {}
        self.previous_lp = {}
        self.envelope = {}

        for sensor_id, sensor in SENSORS.items():

            if sensor["type"] == "piezoresistive":
                
                sensor_name = sensor["name"]

                self.previous_input[sensor_name] = None
                self.previous_hp[sensor_name] = 0
                self.previous_lp[sensor_name] = 0
                self.envelope[sensor_name] = 0

    def process_piezoelectric(self, sensor_name, raw_value):

        if sensor_name not in self.previous_input:

            self.previous_input[sensor_name] = None
            self.previous_hp[sensor_name] = 0.0
            self.previous_lp[sensor_name] = 0.0
            self.envelope[sensor_name] = 0.0
        
        
        
        if self.previous_input[sensor_name] is None:

            self.previous_input[sensor_name] = raw_value

            return {
                "raw": raw_value,
                "bandpass": 0.0,
                "slip_magnitude": 0.0
            }

        #High Pass Filteret

        high_pass = (self.hp_alpha*(self.previous_hp[sensor_name] + raw_value - self.previous_input[sensor_name]))

        self.previous_input[sensor_name] = raw_value
        self.previous_hp[sensor_name] = high_pass


        #Low Pass Filteret

        band_pass = (self.previous_lp[sensor_name] + self.lp_alpha *(high_pass - self.previous_lp[sensor_name]))

        self.previous_lp[sensor_name] = band_pass


        #Her bestemmer vi de abselute værdier

        rectrified = abs(band_pass)


        #Envelope Low Pass Filteret

        slip_magnitude = (self.envelope[sensor_name] + self.envelope_alpha * (rectrified - self.envelope[sensor_name]))

        self.envelope[sensor_name] = slip_magnitude

        return {
            "raw": raw_value,
            "bandpass": band_pass,
            "slip_magnitude": slip_magnitude 

        }

    def process_resistive(self, raw_value): #Dette er gjort kort da jeg ikke ved og vi skal have filter på eller hvordan?


        return {
            "raw": raw_value,
            "force_signal": raw_value
        }


    def process_all(self, readings):

        processed = {}

        for sensor_id, sensor in SENSORS.items():

            sensor_name = sensor["name"]

            raw_value = readings[sensor_name]

            if sensor["type"] == "piezoelectric":

                processed[sensor_name] = (self.process_piezoelectric(sensor_name, raw_value))

            elif sensor["type"] == "piezoresistive":

                processed[sensor_name] = (self.process_resistive(raw_value))


        return processed

