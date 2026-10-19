import time

from Sensor_Config import SENSORS
from Signal_Reading import SignalReader
from Signal_Processing import SignalProcessing
from Signal_Plotting import SignalPlotter
from Data_Logging import DataLogger


SAMPLE_RATE_HZ = 500

SAMPLE_PERIOD = (
    1.0 / SAMPLE_RATE_HZ
)

PRINT_RATE_HZ = 2

PRINT_PERIOD = (
    1.0 / PRINT_RATE_HZ
)

# Create System Components 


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


#Here we set some fake test slip and force up for ID 2 and 8

# Piezoelectric:
reader.set_slip(
    2,
    500
)

# Piezoresistive:
reader.set_force(
    8,
    1000
)



# Timing


start_time = time.perf_counter()

next_sample_time = start_time
next_print_time = start_time



# Main Loop


try:

    while True:

        current_time = time.perf_counter()

        

        if current_time >= next_sample_time:

            elapsed_time = (
                current_time
                - start_time
            )


            readings = reader.read_all()

            processed = (
                processor.process_all(
                    readings
                )
            )

            logger.log(
                elapsed_time,
                processed
            )

            plot_open = plotter.add_sample(
                elapsed_time,
                processed
            )

            if not plot_open:
                break


            next_sample_time += (
                SAMPLE_PERIOD
            )


            
            # Terminal Display
            

            if current_time >= next_print_time:

                print(
                    "\n=========================================="
                )

                print(
                    f"Time: {elapsed_time:.2f} s"
                )


                
                # Piezoelectric
                

                print(
                    "\nPiezoelectric - Slip Magnitude"
                )

                print(
                    "------------------------------------------"
                )

                for sensor_id, sensor in SENSORS.items():

                    if (
                        sensor["type"]
                        == "piezoelectric"
                    ):

                        name = sensor["name"]

                        raw = (
                            processed[name]["raw"]
                        )

                        slip = (
                            processed[name][
                                "slip_magnitude"
                            ]
                        )

                        print(
                            f"{name:<18}"
                            f"Raw: {raw:<6}"
                            f"Slip: {slip:>8.2f}"
                        )


                
                # Piezoresistive                

                print(
                    "\nPiezoresistive - Force Signal"
                )

                print(
                    "------------------------------------------"
                )

                for sensor_id, sensor in SENSORS.items():

                    if (
                        sensor["type"]
                        == "piezoresistive"
                    ):

                        name = sensor["name"]

                        raw = (
                            processed[name]["raw"]
                        )

                        force_signal = (
                            processed[name][
                                "force_signal"
                            ]
                        )

                        print(
                            f"{name:<18}"
                            f"Raw: {raw:<6}"
                            f"Force: {force_signal:>6}"
                        )


                next_print_time += (
                    PRINT_PERIOD
                )



#Shutdown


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