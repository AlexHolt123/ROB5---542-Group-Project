import sys
import time

from machine import Pin, SPI


# ============================================================
# CONFIGURATION
# ============================================================

SAMPLE_RATE_HZ = 500
SAMPLE_PERIOD_US = int(1_000_000 / SAMPLE_RATE_HZ)


# ============================================================
# SPI SETUP
# ============================================================

spi = SPI(
    0,
    baudrate=1_000_000,
    polarity=0,
    phase=0,
    sck=Pin(18),
    mosi=Pin(19),
    miso=Pin(16)
)


# ============================================================
# CHIP SELECT
# ============================================================

CS_FSR = Pin(
    17,
    Pin.OUT,
    value=1
)

CS_PIEZO = Pin(
    20,
    Pin.OUT,
    value=1
)


# ============================================================
# MCP3208 READ FUNCTION
# ============================================================

def read_mcp3208(channel, chip_select):

    if channel < 0 or channel > 7:
        raise ValueError(
            "MCP3208 channel must be 0-7"
        )

    tx = bytearray(3)
    rx = bytearray(3)

    tx[0] = 0x06 | (channel >> 2)
    tx[1] = (channel & 0x03) << 6
    tx[2] = 0x00

    chip_select.value(0)

    spi.write_readinto(
        tx,
        rx
    )

    chip_select.value(1)

    value = (
        ((rx[1] & 0x0F) << 8)
        | rx[2]
    )

    return value


# ============================================================
# READ CURRENT TWO-SENSOR HARDWARE
# ============================================================

def get_hardware_sensor_values():

    # --------------------------------------------------------
    # Current test configuration
    #
    # Piezoelectric sensor:
    # Piezo MCP3208 CH2
    #
    # FSR:
    # FSR MCP3208 CH2
    #
    # All other channels are currently set to zero.
    # --------------------------------------------------------

    piezo_index = read_mcp3208(
        2,
        CS_PIEZO
    )

    fsr_index = read_mcp3208(
        2,
        CS_FSR
    )


    # --------------------------------------------------------
    # 12-value sensor structure
    #
    # Piezo:
    # 0 Palm
    # 1 Thumb
    # 2 Index
    # 3 Middle
    # 4 Ring
    # 5 Pinky
    #
    # FSR:
    # 6  Palm
    # 7  Thumb
    # 8  Index
    # 9  Middle
    # 10 Ring
    # 11 Pinky
    # --------------------------------------------------------

    sensor_values = [
        0,
        0,
        piezo_index,
        0,
        0,
        0,

        0,
        0,
        fsr_index,
        0,
        0,
        0
    ]

    return sensor_values


# ============================================================
# MAIN LOOP
# ============================================================

sequence_number = 0

next_sample_time = time.ticks_us()


while True:

    current_time = time.ticks_us()

    if time.ticks_diff(
        current_time,
        next_sample_time
    ) >= 0:

        # ----------------------------------------------------
        # REAL HARDWARE
        # ----------------------------------------------------

        sensor_values = (
            get_hardware_sensor_values()
        )


        # ----------------------------------------------------
        # CREATE USB PACKET
        # ----------------------------------------------------

        packet = (
            "DATA,"
            + str(sequence_number)
            + ","
            + ",".join(
                str(value)
                for value in sensor_values
            )
            + "\n"
        )


        # ----------------------------------------------------
        # SEND OVER USB
        # ----------------------------------------------------

        sys.stdout.write(packet)


        # ----------------------------------------------------
        # UPDATE SEQUENCE
        # ----------------------------------------------------

        sequence_number += 1


        # ----------------------------------------------------
        # NEXT 500 Hz SAMPLE
        # ----------------------------------------------------

        next_sample_time = (
            time.ticks_add(
                next_sample_time,
                SAMPLE_PERIOD_US
            )
        )