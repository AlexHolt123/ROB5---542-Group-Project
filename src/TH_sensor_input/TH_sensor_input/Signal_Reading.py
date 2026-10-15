
from machine import Pin, SPI
import time


SENSORS = { #Dette skal ændres når vi finder ud af hvilke sensorer er på hvilken kanal
    0: "ElecPalm_1",
    1: "ElecThumb_2",
    2: "ElecIndex_3",
    3: "ElecMiddle_4",
    4: "ElecRing_5",
    5: "ElecPinky_6",

    6: "ResisPalm_1",
    7: "ResisThumb_2",
    8: "ResisIndex_3",
    9: "ResisMiddle_4",
    10: "ResisRing_5",
    11: "ResisPinky_6"
}

#SPI interface setup
spi = SPI(
    0,
    baudrate=1000000,
    polarity=0,
    phase=0,
    sck=Pin(18),
    mosi=Pin(19),
    miso=Pin(16)
)

#Chip select pin setup
cs1 = Pin(17, Pin.OUT)
cs2 = Pin(20, Pin.OUT)

#ADC are inactive when CS is high
cs1.value(1)
cs2.value(1)

def read_mcp3208(channel, cs):
    if channel < 0 or channel > 7:
        raise ValueError("Channel must be between 0 and 7")

    tx = bytearray(3)
    rx = bytearray(3)

    tx[0] = 0x06 | (channel >> 2)  # Start bit + single-ended mode + channel
    tx[1] = ((channel & 0x03) << 6)
    tx[2] = 0x00  # Don't care byte

    cs.value(0)  # Activate the chip select
    spi.write_readinto(tx, rx)  # Send the command and read the response
    cs.value(1)  # Deactivate the chip select
    value = ((rx[1] & 0x0F) << 8) | rx[2]  # Combine the response bytes and reconstruct the 12-bit value
    return value


while True:

    values = []

    for channel in range(8):
        values.append(read_mcp3208(channel, cs1))

    for channel in range(8):
        values.append(read_mcp3208(channel, cs2))

    print("Sensor values:", values)

    time.sleep(0.01)  # Delay for 0.01 second before the next reading

