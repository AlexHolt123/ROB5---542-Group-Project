import sys 
import time

Sample_rate_hz = 500
Sample_period = int(1_000_000 / Sample_rate_hz)

sensor_values = [
    2048,
    2048,
    2048,
    2048,
    2048,
    2048,
    300,
    300,
    300,
    300,
    300,
    300
]

next_sample_time = time.ticks_us()

sequence_number = 0

while True: 
    current_time = time.ticks_us()

    if time.ticks_diff(current_time, next_sample_time) >= 0:

        packet = (
            "Data,"
            + str(sequence_number)
            + ","
            + ",".join(str(value) for value in sensor_values)
            + "\n"
        )

        sys.stdout.write(packet)

        sequence_number += 1

        if sequence_number > 999999999:
            sequence_number = 0

        next_sample_time = time.ticks_add(
            next_sample_time, 
            Sample_period
        )






