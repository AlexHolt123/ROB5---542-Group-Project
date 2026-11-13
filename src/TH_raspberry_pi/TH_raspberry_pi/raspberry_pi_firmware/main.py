# =============================================================================
# Pico firmware: reads 10 tactile channels (2x MCP3208) and streams them over USB.
#   1. SAMPLE_RATE_HZ 500 -> 250. The old loop could not keep up (measured
#      ~333 Hz in the rosbags), so the real rate did not match what
#      Tactile_Processing_Node assumed. 250 Hz is a rate the loop can hold.
#      It MUST match "sample_rate" in Tactile_Processing_Node.py.
#   2. No memory allocation in the loop. The old loop built a new string for
#      every sample (str(), join, +). That fills the heap, and every ~0.46 s
#      (153 samples) the garbage collector paused the loop for a few ms, which
#      showed up as periodic spikes in all piezo channels. Now the packet is
#      written into one buffer that is made once at start-up.
#   3. Automatic garbage collection switched off (nothing is allocated, so
#      there is nothing to clean up).
#   4. If the loop ever falls more than one period behind, it restarts the
#      timing instead of firing a burst of catch-up samples.
# =============================================================================
import gc
import sys
import time

from machine import Pin, SPI


# Configuration

SAMPLE_RATE_HZ = 250          # ROB5: was 500 (must match Tactile_Processing_Node)
SAMPLE_PERIOD_US = int(1_000_000 / SAMPLE_RATE_HZ)

# SPI Setup (unchanged)

spi = SPI(
    0,
    baudrate=1_000_000,
    polarity=0,
    phase=0,
    sck=Pin(18),
    mosi=Pin(19),
    miso=Pin(16)
)

# Chip Selects (unchanged)

CS_FSR = Pin(17, Pin.OUT, value=1)
CS_PIEZO = Pin(20, Pin.OUT, value=1)


# Channel mapping
# Order in the packet: 5 piezo (Thumb, Index, Middle, Ring, Pinky),
#                      then 5 FSR  (Thumb, Index, Middle, Ring, Pinky)

CHANNELS = (
    (CS_PIEZO, 1),   # piezo_thumb
    (CS_PIEZO, 2),   # piezo_index
    (CS_PIEZO, 3),   # piezo_middle
    (CS_PIEZO, 4),   # piezo_ring
    (CS_PIEZO, 5),   # piezo_pinky
    (CS_FSR, 1),     # fsr_thumb
    (CS_FSR, 5),     # fsr_index
    (CS_FSR, 4),     # fsr_middle
    (CS_FSR, 3),     # fsr_ring
    (CS_FSR, 2),     # fsr_pinky
)


# ROB5: SPI buffers made once.
# read_mcp3208(), but without creating two new bytearrays per read.

def mcp3208_command(channel):
    if channel < 0 or channel > 7:
        raise ValueError("MCP3208 channel must be 0-7")
    return bytearray((0x06 | (channel >> 2), (channel & 0x03) << 6, 0x00))

READS = tuple((cs, mcp3208_command(ch)) for cs, ch in CHANNELS)
rx = bytearray(3)


# ROB5: packet buffer made once.
#   "DATA," + 9-digit sequence + 10 x ("," + 4 digits) + "\n" = 65 bytes
# 9 digits, because numbers above ~1 073 000 000 are no longer "small ints" in
# MicroPython and would be allocated on the heap again. At 250 Hz the sequence
# wraps to 0 after ~46 days (pico_serial_node then logs one sequence jump).

SEQ_DIGITS = 9
VALUE_DIGITS = 4
SEQ_START = 5
VALUES_START = SEQ_START + SEQ_DIGITS
PACKET_LENGTH = VALUES_START + len(CHANNELS) * (1 + VALUE_DIGITS) + 1
SEQ_WRAP = 10 ** SEQ_DIGITS

packet = bytearray(PACKET_LENGTH)
packet[0:5] = b"DATA,"
for i in range(len(CHANNELS)):
    packet[VALUES_START + i * (1 + VALUE_DIGITS)] = ord(",")
packet[PACKET_LENGTH - 1] = ord("\n")


# Send over USB without going through a str
try:
    usb_write = sys.stdout.buffer.write
except AttributeError:
    usb_write = sys.stdout.write


# Main Loop

def main():
    sequence_number = 0

    # ROB5: clean the heap once, then switch automatic GC off. The loop does
    # not allocate, so the heap should never fill (if it ever did, MicroPython
    # still collects by itself as a last resort).
    # NOTE: no periodic gc.mem_free() check: it scans the whole heap, paused
    # the loop for a few ms once per second and caused a spike every 250
    # samples (seen in the 13 Nov sensor_log.csv).
    gc.collect()
    gc.disable()

    next_sample_time = time.ticks_us()

    while True:

        current_time = time.ticks_us()
        late = time.ticks_diff(current_time, next_sample_time)

        if late < 0:
            continue

        # Read all 10 channels (same as get_hardware_sensor_values) and write
        # each value as 4 ASCII digits straight into the packet buffer.
        # Written out inline (no helper function) and only small ints are
        # used, so nothing is allocated. 48 = ord("0").
        i = VALUES_START + VALUE_DIGITS      # index of the last digit
        for cs, tx in READS:
            cs.value(0)
            spi.write_readinto(tx, rx)
            cs.value(1)
            value = ((rx[1] & 0x0F) << 8) | rx[2]   # 0..4095
            packet[i] = 48 + value % 10
            value //= 10
            packet[i - 1] = 48 + value % 10
            value //= 10
            packet[i - 2] = 48 + value % 10
            packet[i - 3] = 48 + value // 10
            i += 1 + VALUE_DIGITS

        value = sequence_number
        i = SEQ_START + SEQ_DIGITS - 1
        for _ in range(SEQ_DIGITS):
            packet[i] = 48 + value % 10
            value //= 10
            i -= 1

        # Send Over USB
        usb_write(packet)

        # Update Sequence Number
        sequence_number += 1
        if sequence_number >= SEQ_WRAP:
            sequence_number = 0

        # Next Sample. ROB5: if we are more than one period behind (e.g. the
        # USB host stopped reading for a moment), restart the timing instead
        # of sending a burst of samples taken back-to-back.
        if late > SAMPLE_PERIOD_US:
            next_sample_time = time.ticks_add(current_time, SAMPLE_PERIOD_US)
        else:
            next_sample_time = time.ticks_add(next_sample_time, SAMPLE_PERIOD_US)


main()
