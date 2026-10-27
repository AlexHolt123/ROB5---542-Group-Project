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



# Hardware Sensor Values


def get_hardware_sensor_values():


    piezo_thumb = read_mcp3208(
        1,
        CS_PIEZO
    )

    piezo_index = read_mcp3208(
        2,
        CS_PIEZO
    )

    piezo_middle = read_mcp3208(
        3,
        CS_PIEZO
    )

    piezo_ring = read_mcp3208(
        4,
        CS_PIEZO
    )

    piezo_pinky = read_mcp3208(
        5,
        CS_PIEZO
    )

    fsr_thumb = read_mcp3208(
        1,
        CS_FSR
    )

    fsr_index = read_mcp3208(
        2,
        CS_FSR
    )

    fsr_middle = read_mcp3208(
        3,
        CS_FSR
    )

    fsr_ring = read_mcp3208(
        4,
        CS_FSR
    )

    fsr_pinky = read_mcp3208(
        5,
        CS_FSR
    )

    sensor_values = [

        piezo_thumb,
        piezo_index,
        piezo_middle,
        piezo_ring,
        piezo_pinky,

        fsr_thumb,
        fsr_index,
        fsr_middle,
        fsr_ring,
        fsr_pinky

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