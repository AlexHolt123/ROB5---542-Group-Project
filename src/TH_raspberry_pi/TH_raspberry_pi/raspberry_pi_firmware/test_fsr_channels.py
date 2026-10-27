from machine import Pin, SPI
import time


spi = SPI(
    0,
    baudrate=1_000_000,
    polarity=0,
    phase=0,
    sck=Pin(18),
    mosi=Pin(19),
    miso=Pin(16)
)

CS_FSR = Pin(17, Pin.OUT, value=1)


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


while True:

    values = []

    for channel in range(8):

        values.append(
            read_mcp3208(
                channel,
                CS_FSR
            )
        )


    print(
        "CH0:", values[0],
        "CH1:", values[1],
        "CH2:", values[2],
        "CH3:", values[3],
        "CH4:", values[4],
        "CH5:", values[5],
        "CH6:", values[6],
        "CH7:", values[7]
    )


    time.sleep_ms(200)