import sys
import time

from machine import Pin, SPI


# ================================================
# SETTINGS
# ================================================

SAMPLE_RATE_HZ = 500
SAMPLE_PERIOD_US = int(1_000_000 / SAMPLE_RATE_HZ)


# ================================================
# SPI PIN CONFIGURATION
# ================================================

# Shared SPI bus:
#
# GP18 -> MCP3208 CLK
# GP19 -> MCP3208 DIN
# GP16 <- MCP3208 DOUT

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
# CHIP SELECT PINS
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
# MCP3208 READ FUNCTION
# ================================================

def read_mcp3208(channel, chip_select):

    if channel < 0 or channel > 7:
        raise ValueError(
            "MCP3208 channel must be 0-7"
        )

    # --------------------------------------------
    # CREATE SPI COMMAND
    # --------------------------------------------

    tx = bytearray(3)
    rx = bytearray(3)

    # Start bit + single-ended mode + channel D2
    tx[0] = 0x06 | (channel >> 2)

    # Channel bits D1 and D0
    tx[1] = (channel & 0x03) << 6

    tx[2] = 0x00


    # --------------------------------------------
    # READ ADC
    # --------------------------------------------

    chip_select.value(0)

    spi.write_readinto(
        tx,
        rx
    )

    chip_select.value(1)


    # --------------------------------------------
    # COMBINE 12-BIT RESULT
    # --------------------------------------------

    value = (
        ((rx[1] & 0x0F) << 8)
        | rx[2]
    )

    return value


# ================================================
# TIMING
# ================================================

next_sample_time = time.ticks_us()

sequence_number = 0


# ================================================
# MAIN LOOP
# ================================================

while True:

    current_time = time.ticks_us()

    if time.ticks_diff(
        current_time,
        next_sample_time
    ) >= 0:

        # ========================================
        # READ PIEZOELECTRIC ADC
        # ========================================

        # GP20 selects the piezo MCP3208.
        #
        # CH0 ElecPalm
        # CH1 ElecThumb
        # CH2 ElecIndex
        # CH3 ElecMiddle
        # CH4 ElecRing
        # CH5 ElecPinky

        piezo_values = [
            read_mcp3208(
                channel,
                CS_PIEZO
            )
            for channel in range(6)
        ]


        # ========================================
        # READ FSR ADC
        # ========================================

        # GP17 selects the FSR MCP3208.
        #
        # CH0 ResisPalm
        # CH1 ResisThumb
        # CH2 ResisIndex
        # CH3 ResisMiddle
        # CH4 ResisRing
        # CH5 ResisPinky

        fsr_values = [
            read_mcp3208(
                channel,
                CS_FSR
            )
            for channel in range(6)
        ]


        # ========================================
        # COMPLETE 12-SENSOR SCAN
        # ========================================

        sensor_values = (
            piezo_values
            + fsr_values
        )


        # ========================================
        # CREATE USB PACKET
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
        # SEND TO COMPUTER
        # ========================================

        sys.stdout.write(packet)


        # ========================================
        # SEQUENCE NUMBER
        # ========================================

        sequence_number += 1

        if sequence_number > 999999999:
            sequence_number = 0


        # ========================================
        # NEXT 500 Hz SCAN
        # ========================================

        next_sample_time = time.ticks_add(
            next_sample_time,
            SAMPLE_PERIOD_US
        )