import time

from Signal_Processing import SignalProcessing
from Signal_Reading import SignalReader
from Sensor_Config import SENSORS

#Indstillinger for Sample Rate mm.

Sample_Rate_Hz = 500 #Hz
Sample_Period = 1.0 / Sample_Rate_Hz

Print_Rate_Hz = 10 #Hz
Print_Period = 1.0 / Print_Rate_Hz

#Her siger vi om det er simulation eller hardware mode
reader = SignalReader(mode="simulation")

processor = SignalProcessing(
    sample_rate=Sample_Rate_Hz
)


#Hvis vi bruger simulations mode

reader.set_slip(2, 500)
reader.set_force(8,1000)

#Timing

next_sample_time = time.perf_counter()
next_print_time = time.perf_counter()

#Loop af vores læste data

try:
    while True:

        current_time = time.perf_counter()

        if current_time >= next_sample_time:

            readings = reader.read_all()

            processed = processor.process_all(readings)

            next_sample_time += Sample_Period

            if current_time >= next_print_time:

                print("\n------------------------------------------")

                for sensor_id, sensor in SENSORS.items():

                    sensor_name = sensor["name"]
                    sensor_type = sensor["type"]



                    if sensor_type == "piezoelectric":

                        raw = processed[sensor_name]["raw"]
                        bandpass = processed[sensor_name]["bandpass"]
                        slip = processed[sensor_name]["bandpass"]

                        print(
                            f"{sensor_name:<18}"
                            f" Raw: {raw:<6}"
                            f" Bandpass: {bandpass:>8.2f}"
                            f" Slip: {slip:>8.2f}"
                        )

                    elif sensor_type == "piezoresistive":

                        raw = processed[sensor_name]["raw"]

                        print(
                            f"{sensor_name:<18}"
                            f" Raw: {raw}"
                        )

                next_print_time += Print_Period


except KeyboardInterrupt:
    print("\nProgrammet er stoppet af brugeren.")
