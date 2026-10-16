import time

from Sensor_Config import SENSORS
from Signal_Reading import SignalReader
from Signal_Processing import SignalProcessing
from Signal_Plotting import SignalPlotter
from Data_Logging import DataLogger



# SETTINGS


SAMPLE_RATE_HZ = 500

SAMPLE_PERIOD = (
    1.0 / SAMPLE_RATE_HZ
)

PRINT_RATE_HZ = 2

PRINT_PERIOD = (
    1.0 / PRINT_RATE_HZ
)



# CREATE SYSTEM COMPONENTS


reader = SignalReader(
    mode="simulation"
)

processor = SignalProcessing(
    sample_rate=SAMPLE_RATE_HZ
)

plotter = SignalPlotter(
    sample_rate=SAMPLE_RATE_HZ,
    window_seconds=5,
    update_rate=10
)

logger = DataLogger()



# SIMULATED TEST CONDITIONS


# Simulated slip:
# ID 2 = ElecIndex_2
reader.set_slip(
    2,
    500
)

# Simulated force:
# ID 8 = ResisIndex_8
reader.set_force(
    8,
    1000
)



# TIMING


start_time = time.perf_counter()

next_sample_time = start_time
next_print_time = start_time



# MAIN LOOP


try:

    while True:

        current_time = time.perf_counter()

        
        # SAMPLE
        

        if current_time >= next_sample_time:

            # Time since program started
            elapsed_time = (
                current_time
                - start_time
            )

            
            # Read sensors
            

            readings = reader.read_all()

            
            # Process signals
            

            processed = (
                processor.process_all(
                    readings
                )
            )

            
            # Log data
            

            logger.log(
                elapsed_time,
                processed
            )

            
            # Update plot buffers
            

            plotter.add_sample(
                elapsed_time,
                processed
            )

            # Next 500 Hz sample
            next_sample_time += (
                SAMPLE_PERIOD
            )


            
            # Terminal Status
            

            if current_time >= next_print_time:

                print(
                    "\n------------------------------"
                )

                print(
                    f"Time: "
                    f"{elapsed_time:.2f} s"
                )

                print(
                    "\nSlip magnitudes:"
                )

                for sensor_id, sensor in SENSORS.items():

                    if (
                        sensor["type"]
                        == "piezoelectric"
                    ):

                        name = sensor["name"]

                        slip = (
                            processed[name][
                                "slip_magnitude"
                            ]
                        )

                        print(
                            f"{name:<18}"
                            f"{slip:>8.2f}"
                        )

                next_print_time += (
                    PRINT_PERIOD
                )



# Shutdown


except KeyboardInterrupt:

    print(
        "\nStopping tactile sensor system..."
    )


finally:

    logger.close()

    plotter.close()

    print(
        "Sensor system stopped."
    )