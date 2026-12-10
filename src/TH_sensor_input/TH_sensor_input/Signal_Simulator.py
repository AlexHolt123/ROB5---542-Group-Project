# Produces bounded ADC-like readings with configurable force, slip, and noise.
import random
from Sensor_Config import SENSORS

ADC_MIN = 0 
ADC_MAX = 4095

class SignalSimulator:

    def __init__(self):

        #Simulate Force
        self.force = {}

        #Simulate Slip
        self.slip = {}

        for sensor_id, sensor in SENSORS.items():

            if sensor["type"] == "piezoresistive":
                self.force[sensor_id] = 0
            elif sensor["type"] == "piezoelectric":
                self.slip[sensor_id] = 0

    def set_force(self, sensor_id, force_level):
        """
        Simulate force på vores piezoresistive
        
        force_level er ADC counts Så 0 = ingen kraft, 4095 = max kraft
        """

        self.force[sensor_id] = force_level


    def set_slip(self, sensor_id, slip_level):
        """
        Simulate slip på vores piezoelectric
        
        slip_level er ADC counts Så 0 = ingen slip, 4095 = max slip
        """

        self.slip[sensor_id] = slip_level

    def read_sensor(self, sensor_id):

        sensor = SENSORS[sensor_id]

        if sensor["type"] == "piezoresistive":

            baseline = 300

            noise = random.randint(-5, 5)

            value = (
                baseline
                + self.force[sensor_id]
                + noise
            )

        elif sensor["type"] == "piezoelectric":

            baseline = 2048 #Fordi vi halvere vores værdi ned til 2.5V eller 1.67V

            noise = random.randint(-3,3)

            vibration = random.randint(
                -self.slip[sensor_id],
                self.slip[sensor_id]
            )

            value = (
                baseline
                + noise
                + vibration
            )

        else:
            value = 0


        value = max(ADC_MIN, min(ADC_MAX, value))

        return value

    def read_all(self):

        readings = {}

        for sensor_id, sensor in SENSORS.items():

            value = self.read_sensor(sensor_id)

            readings[sensor["name"]] = value

        return readings



