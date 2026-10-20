
# Maintains rolling sensor histories and refreshes the live diagnostic plots.
from collections import deque 
import matplotlib.pyplot as plt
from TH_sensor_input.Sensor_Config import SENSORS


class SignalPlotter:

    def __init__(self, sample_rate = 500, window_seconds = 5, update_rate = 10):

        self.sample_rate = sample_rate
        self.window_seconds = window_seconds
        self.update_period = 1.0 / update_rate

        self.buffer_size = int(sample_rate * window_seconds)

        #Gruppering af Senser typerne

        self.piezo_sensors = []
        self.resistive_sensors = []

        for sensor_id, sensor in SENSORS.items():

            if sensor["type"] == "piezoelectric":
                self.piezo_sensors.append(sensor["name"])

            elif sensor["type"] == "piezoresistive":
                self.resistive_sensors.append(sensor["name"])


        #Data Buffers

        self.time_buffer = deque(maxlen=self.buffer_size)

        self.raw_buffers = {}

        for sensor_id, sensor in SENSORS.items():

            sensor_name = sensor["name"]

            self.raw_buffers[sensor_name] = deque(maxlen = self.buffer_size)

        self.slip_buffers = {}

        for sensor_name in self.piezo_sensors:

            self.slip_buffers[sensor_name] = deque(maxlen = self.buffer_size)


        #Her laver vi vores plot

        plt.ion()

        self.figure, self.axes = plt.subplots(3, 1, figsize = (12,9), sharex = True)

        self.piezo_raw_axis = self.axes[0]
        self.slip_axis = self.axes[1]
        self.resistive_axis = self.axes[2]


        #Electric Raw Signals

        self.piezo_raw_lines = {}

        for sensor_name in self.piezo_sensors:

            line, = self.piezo_raw_axis.plot([], [], label = sensor_name)

            self.piezo_raw_lines[sensor_name] = line

        self.piezo_raw_axis.set_title("Piezoelectric Raw Signals")

        self.piezo_raw_axis.set_ylabel("ADC value")

        self.piezo_raw_axis.grid(True)

        self.piezo_raw_axis.legend(loc = "upper right")

        #Slip Magnitude


        self.slip_lines = {}

        for sensor_name in self.piezo_sensors:

            line, = self.slip_axis.plot([], [], label = sensor_name)

            self.slip_lines[sensor_name] = line

        self.slip_axis.set_title("Processed Slip Magnitude")

        self.slip_axis.set_ylabel("Magnitude")

        self.slip_axis.grid(True)

        self.slip_axis.legend(loc = "upper right")

        #Resistive Raw Signal

        self.resistive_lines = {}

        for sensor_name in self.resistive_sensors:

            line, = self.resistive_axis.plot([], [], label = sensor_name)

            self.resistive_lines[sensor_name] = line

        self.resistive_axis.set_title("Piezoresistive Raw Signals")

        self.resistive_axis.set_ylabel("ADC value")

        self.resistive_axis.set_xlabel("Time [s]")

        self.resistive_axis.grid(True)

        self.resistive_axis.legend(loc = "upper right")

        self.figure.tight_layout()

        self.last_update_time = 0.0

    def add_sample(self, timestamp, processed): 

        if not plt.fignum_exists(self.figure.number):
            return False

        #Store Time

        self.time_buffer.append(timestamp)

        #Store Electric Data

        for sensor_name in self.piezo_sensors:

            self.raw_buffers[sensor_name].append(processed[sensor_name]["raw"])

            self.slip_buffers[sensor_name].append(processed[sensor_name]["slip_magnitude"])

        #Store Resistive Data

        for sensor_name in self.resistive_sensors:

            self.raw_buffers[sensor_name].append(processed[sensor_name]["raw"])


        #Only Redraw At Selected Rate

        if (timestamp - self.last_update_time >= self.update_period):

            self.update_plot()

            self.last_update_time = timestamp

        return True

    def update_plot(self):

        if not plt.fignum_exists(self.figure.number):
            return

        times = list(self.time_buffer)

        if len(times) < 2:
            return


        #Electric Raw

        for sensor_name in self.piezo_sensors:

            self.piezo_raw_lines[sensor_name].set_data(times, list(self.raw_buffers[sensor_name]))

        #Slip Magnitude

        for sensor_name in self.piezo_sensors:

            self.slip_lines[sensor_name].set_data(times, list(self.slip_buffers[sensor_name]))

        #Resistive Raw

        for sensor_name in self.resistive_sensors:

            self.resistive_lines[sensor_name].set_data(times, list(self.raw_buffers[sensor_name]))


        #Moving the Window

        newest_time = times[-1]

        oldest_time = max(0, newest_time - self.window_seconds)

        for axis in self.axes:

            axis.set_xlim(oldest_time, newest_time)

            axis.relim()
            axis.autoscale_view(scalex = False, scaley = True)

        self.figure.canvas.draw_idle()
        self.figure.canvas.flush_events()

        if plt.fignum_exists(self.figure.number):
            plt.pause(0.001)



    def close(self):

        plt.ioff()
        plt.close(self.figure)
