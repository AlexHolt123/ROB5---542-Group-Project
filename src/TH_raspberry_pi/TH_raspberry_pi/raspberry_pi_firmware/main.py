import sys
import time

from machine import Pin, SPI


# ============================================================
# CONFIGURATION
# ============================================================

SAMPLE_RATE_HZ = 500
SAMPLE_PERIOD_US = int(1_000_000 / SAMPLE_RATE_HZ)

# Current physical sensor channels
PIEZO_CHANNEL = 2
FSR_CHANNEL = 2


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
# CHIP SELECTS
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
# MCP3208 READ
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

    return (
        ((rx[1] & 0x0F) << 8)
        | rx[2]
    )


# ============================================================
# REAL HARDWARE SENSOR VALUES
# ============================================================

def get_hardware_sensor_values():

    # Read the two sensors currently connected.

    piezo_index = read_mcp3208(
        PIEZO_CHANNEL,
        CS_PIEZO
    )

    fsr_index = read_mcp3208(
        FSR_CHANNEL,
        CS_FSR
    )


    # Keep the complete 12-sensor structure.
    #
    # 0  ElecPalm
    # 1  ElecThumb
    # 2  ElecIndex
    # 3  ElecMiddle
    # 4  ElecRing
    # 5  ElecPinky
    #
    # 6  ResisPalm
    # 7  ResisThumb
    # 8  ResisIndex
    # 9  ResisMiddle
    # 10 ResisRing
    # 11 ResisPinky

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
        # REAL SENSOR ACQUISITION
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
        # UPDATE SEQUENCE NUMBER
        # ----------------------------------------------------

        sequence_number += 1


        # ----------------------------------------------------
        # NEXT SAMPLE
        # ----------------------------------------------------

        next_sample_time = time.ticks_add(
            next_sample_time,
            SAMPLE_PERIOD_US
        )