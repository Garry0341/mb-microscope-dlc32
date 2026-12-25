# Raspberry Pi Pico (RP2040), MicroPython. Run via mpremote on the sensor ONLY.
from machine import Pin, SPI
from time import sleep_us, ticks_us, ticks_diff
from struct import unpack_from
import gc

cs = Pin(9, Pin.OUT, value=1)
bus = SPI(1, baudrate=4000000, polarity=1, phase=1, sck=Pin(10), mosi=Pin(11), miso=Pin(8))
count = 9600
data = bytearray(count * 6)
frame = bytearray(6)
one = bytearray(1)


def write(register, value):
    buf = bytes((register, value))
    cs.off()
    bus.write(buf)
    cs.on()


def read(command, dest):
    cs.off()
    bus.write(command)
    bus.readinto(dest)
    cs.on()


def acquire():
    write(0x2d, 0)
    write(0x38, 0)      # discard stale samples
    write(0x31, 0x0b)   # full resolution, +/-16 g, four wire
    write(0x2c, 0x0e)   # 1600 Hz nominal
    write(0x38, 0x80)   # stream FIFO
    gc.collect()
    print("# ACQUIRING 6 s")
    write(0x2d, 8)
    start = ticks_us()
    i = 0
    while i < count:
        if ticks_diff(ticks_us(), start) > 8000000:
            raise ValueError("sensor timeout")
        read(b"\xb9", one)
        depth = one[0] & 63
        if depth >= 32:
            raise ValueError("FIFO full, discard recording")
        if not depth:
            sleep_us(50)
            continue
        for _ in range(min(depth, count-i)):
            read(b"\xf2", frame)
            if not i:
                first = ticks_us()
            for j in range(6):
                data[i*6+j] = frame[j]
            i += 1
            sleep_us(6)
    return ticks_diff(ticks_us(), first)


read(b"\x80", one)
if one[0] != 0xe5:
    raise ValueError("ADXL345 ID")
try:
    elapsed = acquire()
finally:
    cs.on()
    write(0x2d, 0)
if not 5000000 < elapsed < 7000000:
    raise ValueError("unexpected sample clock")
for i in range(count):
    x, y, z = unpack_from("<hhh", data, 6*i)
    if max(abs(x), abs(y), abs(z)) >= 4094:
        raise ValueError("clipped data")
    print("%.8f,%d,%d,%d" % (elapsed * 1e-6 * i / (count-1), x, y, z))
print("# END")
