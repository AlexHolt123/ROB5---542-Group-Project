import time

from machine import Pin, SPI


# ============================================
# SPI SETUP
# ============================================

spi = SPI(
    0,
    baudrate=1_000_000,
    polarity=0,
    phase=0,
    sck=Pin(18),
    mosi=Pin(19),
    miso=Pin(16)
)


# ============================================
# CHIP SELECTS
# ============================================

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


# ============================================
# MCP3208 READ
# ============================================

def read_mcp3208(channel, chip_select):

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


# ============================================
# TEST LOOP
# ============================================

while True:

    piezo_values = [
        read_mcp3208(
            channel,
            CS_PIEZO
        )
        for channel in range(8)
    ]

    fsr_values = [
        read_mcp3208(
            channel,
            CS_FSR
        )
        for channel in range(8)
    ]


    print(
        "PIEZO:",
        piezo_values
    )

    print(
        "FSR:  ",
        fsr_values
    )

    print()


    # Slow output down so changes are easy to see.
    time.sleep(0.2)