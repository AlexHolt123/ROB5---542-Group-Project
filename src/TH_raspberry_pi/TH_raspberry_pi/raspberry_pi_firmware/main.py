import sys
import time
import random

from machine import Pin, SPI


# ================================================
# SETTINGS
# ================================================

SAMPLE_RATE_HZ = 500

SAMPLE_PERIOD_US = int(
    1_000_000 / SAMPLE_RATE_HZ
)


# ================================================
# SPI CONFIGURATION
# ================================================

# Shared by both MCP3208 ADCs
#
# GP18 -> CLK
# GP19 -> DIN / MOSI
# GP16 <- DOUT / MISO

spi = SPI(
    0,
    baudrate=1_000_000,
    polarity=0,
    phase=0,
    sck=Pin(18),
    mosi=Pin(19),
    miso=Pin(16)
)


# ================================================
# CHIP SELECT
# ================================================

# FSR / piezoresistive MCP3208
CS_FSR = Pin(
    17,
    Pin.OUT,
    value=1
)

# Piezoelectric MCP3208
CS_PIEZO = Pin(
    20,
    Pin.OUT,
    value=1
)


# ================================================
# HELPER
# ================================================

def clamp(value, minimum=0, maximum=4095):

    if value < minimum:
        return minimum

    if value > maximum:
        return maximum

    return value


# ================================================
# MCP3208 READ
# ================================================

def read_mcp3208(channel, chip_select):

    if channel < 0 or channel > 7:

        raise ValueError(
            "MCP3208 channel must be 0-7"
        )

    tx = bytearray(3)
    rx = bytearray(3)

    # MCP3208 SPI command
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


# ================================================
# REAL HARDWARE SENSOR READING
# ================================================

def get_hardware_sensor_values():

    # --------------------------------------------
    # PIEZOELECTRIC MCP3208
    # --------------------------------------------

    piezo_values = []

    for channel in range(6):

        value = read_mcp3208(
            channel,
            CS_PIEZO
        )

        piezo_values.append(
            value
        )


    # --------------------------------------------
    # PIEZORESISTIVE / FSR MCP3208
    # --------------------------------------------

    fsr_values = []

    for channel in range(6):

        value = read_mcp3208(
            channel,
            CS_FSR
        )

        fsr_values.append(
            value
        )


    # Sensor order:
    #
    # 0-5  = piezoelectric
    # 6-11 = piezoresistive

    return (
        piezo_values
        + fsr_values
    )


# ================================================
# SIMULATED SENSOR READING
# ================================================

def get_simulated_sensor_values(sequence_number):

    # --------------------------------------------
    # NORMAL PIEZO VALUES
    # --------------------------------------------

    piezo_values = []

    for i in range(6):

        value = (
            2048
            + random.randint(-3, 3)
        )

        piezo_values.append(
            value
        )


    # --------------------------------------------
    # NORMAL FSR VALUES
    # --------------------------------------------

    fsr_values = []

    for i in range(6):

        value = (
            300
            + random.randint(-5, 5)
        )

        fsr_values.append(
            value
        )


    # ============================================
    # SIMULATED TEST CYCLE
    # ============================================

    # Repeat every 6 seconds

    cycle_length = (
        SAMPLE_RATE_HZ * 10 
    )

    cycle_position = (
        sequence_number
        % cycle_length
    )


    # --------------------------------------------
    # INDEX FINGER CONTACT
    # --------------------------------------------

    # From second 1 to second 4:
    #
    # Simulate the index finger pressing
    # against the cable.

    if (
        SAMPLE_RATE_HZ
        <= cycle_position
        < SAMPLE_RATE_HZ * 8
    ):

        fsr_values[2] = (
            1300
            + random.randint(-15, 15)
        )


    # --------------------------------------------
    # INDEX FINGER SLIP
    # --------------------------------------------

    # From second 2 to second 3:
    #
    # Simulate vibration/slip on
    # ElecIndex_2.

    if (
        SAMPLE_RATE_HZ * 2
        <= cycle_position
        < SAMPLE_RATE_HZ * 3
    ):

        piezo_values[2] = clamp(
            2048
            + random.randint(
                -450,
                450
            )
        )


    return (
        piezo_values
        + fsr_values
    )


# ================================================
# TIMING
# ================================================

next_sample_time = (
    time.ticks_us()
)

sequence_number = 0


# ================================================
# MAIN LOOP
# ================================================

while True:

    current_time = (
        time.ticks_us()
    )

    if time.ticks_diff(
        current_time,
        next_sample_time
    ) >= 0:


        # ========================================
        # SENSOR ACQUISITION
        # ========================================

        # ----------------------------------------
        # CURRENTLY:
        # simulated sensors
        # ----------------------------------------

        sensor_values = get_simulated_sensor_values(
            sequence_number
        )


        # ----------------------------------------
        # LATER, WHEN PCB IS READY:
        #
        # Replace the line above with:
        #
        # sensor_values = get_hardware_sensor_values()
        #
        # NOTHING BELOW THIS POINT CHANGES.
        # ----------------------------------------


        # ========================================
        # CREATE DATA PACKET
        # ========================================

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


        # ========================================
        # SEND OVER USB
        # ========================================

        sys.stdout.write(
            packet
        )


        # ========================================
        # SEQUENCE NUMBER
        # ========================================

        sequence_number += 1

        if sequence_number > 999999999:

            sequence_number = 0


        # ========================================
        # NEXT 500 Hz SAMPLE
        # ========================================

        next_sample_time = (
            time.ticks_add(
                next_sample_time,
                SAMPLE_PERIOD_US
            )
        )