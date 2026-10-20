
# Writes raw and processed tactile samples to a timestamped sensor log stream.
import csv 

from datetime import datetime
from pathlib import Path

from TH_sensor_input.Sensor_Config import SENSORS



class DataLogger:

    def __init__(self):

        #Her laver vi vores Log Directory

        self.log_directory = Path("logs")

        self.log_directory.mkdir(exist_ok = True)

        #Create file name

        self.file_path = (self.log_directory / "sensor_log.csv")

                #timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")

                #self.file_path = (self.log_directory / f"sensor_log_{timestamp}.csv")

        #Sensor Grupper

        self.all_sensors = []
        self.piezo_sensors = []
        self.resistive_sensors = []

        for sensor_id, sensor in SENSORS.items():

            sensor_name = sensor["name"]

            self.all_sensors.append(sensor_name)

            if sensor["type"] == "piezoelectric":

                self.piezo_sensors.append(sensor_name)

            elif sensor["type"] == "piezoresistive":
                self.resistive_sensors.append(sensor_name)

        # Open CSV

        self.file = open(self.file_path, "w", newline = "")

        self.writer = csv.writer(self.file)

        #Create Header

        header = ["Time_s"]

        #Raw værdier fra alle 12 sensor

        for sensor_name in self.all_sensors:

            header.append(f"{sensor_name}_Raw")

        #Bandpass for Electirc

        for sensor_name in self.piezo_sensors:

            header.append(f"{sensor_name}_Bandpass")

        #Slip Magnitude

        for sensor_name in self.piezo_sensors:

            header.append(f"{sensor_name}_Slip")

        self.writer.writerow(header)

        self.sample_counter = 0

        print(f"Logging data to: {self.file_path}")


    def log(self, timestamp, processed):

        row = [timestamp]


        #Raw værider

        for sensor_name in self.all_sensors:

            row.append(processed[sensor_name]["raw"])


        #Bandpass

        for sensor_name in self.piezo_sensors:

            row.append(processed[sensor_name]["bandpass"])

        #Slip Magnitude

        for sensor_name in self.piezo_sensors:

            row.append(processed[sensor_name]["slip_magnitude"])

        self.writer.writerow(row)

        self.sample_counter += 1

        #Dont flush disk hver gang du runner 

        if self.sample_counter >= 100:

            self.file.flush()

            self.sample_counter = 0

    def close(self):

        self.file.flush()
        self.file.close()

        print(f"Log saved to: {self.file_path}")

