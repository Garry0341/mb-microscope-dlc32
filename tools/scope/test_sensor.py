"""Mock SPI and Pico time, run the actual MicroPython reader and CSV decoder."""
import contextlib
import io
from pathlib import Path
import runpy
import struct
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from capture import decode
import calibrate


def simulate(fault="", hz=48):
    time = 0
    index = 0
    regs = {}
    class Bus:
        def __init__(self, *args, **kwargs):
            assert kwargs["polarity"] == kwargs["phase"] == 1
        def write(self, buf):
            self.cmd = buf[0]
            if len(buf) == 2:
                regs[buf[0]] = buf[1]
        def readinto(self, buf):
            nonlocal index, time
            if self.cmd == 0x80:
                buf[0] = 0 if fault=="id" else 0xe5
            elif self.cmd == 0xb9:
                buf[0] = 32 if fault=="overflow" else 1
            else:
                assert self.cmd == 0xf2 and regs[0x2c]==14 and regs[0x38]==128
                time += 625
                x = int(500*np.sin(2*np.pi*hz*index/1600))
                buf[:] = struct.pack("<hhh", 4094 if fault=="clip" else x, 0, 256)
                index += 1
    fake = SimpleNamespace(Pin=type("Pin",(),dict(OUT=1,__init__=lambda *a,**k:None,
                                                  on=lambda s:None,off=lambda s:None)),SPI=Bus)
    timer = SimpleNamespace(ticks_us=lambda:time,ticks_diff=lambda a,b:a-b,sleep_us=lambda _:None)
    output = io.StringIO()
    with patch.dict("sys.modules",machine=fake,time=timer),contextlib.redirect_stdout(output):
        runpy.run_path(str(Path(__file__).with_name("pico_collect.py")))
    assert regs[0x2d] == 0
    return output.getvalue().encode("ascii")


if __name__ == "__main__":
    for error in ["id", "overflow", "clip", "partial"]:
        try:
            if error == "partial":
                decode(simulate()[:-12])
            else:
                simulate(error)
        except ValueError:
            continue
        raise AssertionError(error)
    fit = []
    for hz in (48, 18):
        data = decode(simulate(hz=hz))
        assert np.allclose(np.diff(data[:,0]), 1/1600)
        fit.append(calibrate.choose([("test", data)]))
        assert abs(fit[-1]["peaks_hz"][0] - hz) < 1
    result = calibrate.profile(*fit)
    assert result["tail_ms"] < 81.92
    print("Pico SPI mock, 9600 samples, ID/FIFO/clipping/truncation and low-frequency fit passed")
