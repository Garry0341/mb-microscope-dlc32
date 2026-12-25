"""Collect only from an explicitly named MicroPython Pico over USB."""
import argparse
from pathlib import Path
import sys
import subprocess
import numpy as np


def decode(payload):
    lines = payload.decode("ascii").splitlines()
    start = lines.index("# ACQUIRING 6 s")
    stop = lines.index("# END", start)
    if stop - start != 9601:
        raise ValueError("short capture")
    raw = np.loadtxt(lines[start+1:stop], delimiter=",")
    if raw.shape != (9600, 4) or not np.isfinite(raw).all() or np.any(np.diff(raw[:,0]) <= 0):
        raise ValueError("invalid sample")
    return raw


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--pico", required=True, help="RP2040 USB serial port")
    cli.add_argument("file", type=Path)
    args = cli.parse_args()
    if args.file.exists():
        cli.error("choose a new file for this recording")
    print("Pico • 看到开始提示后，沿指定方向轻敲支架。")
    script = Path(__file__).with_name("pico_collect.py")
    command = [sys.executable, "-m", "mpremote", "connect", args.pico, "run", str(script)]
    with subprocess.Popen(command, stdout=subprocess.PIPE) as proc:
        header = []
        for line in proc.stdout:
            header.append(line)
            if line.strip() == b"# ACQUIRING 6 s":
                print("正在采集，约 6 秒。", flush=True)
                break
        payload = b"".join(header) + proc.stdout.read()
        if proc.wait():
            raise SystemExit("mpremote failed, no CSV written")
    data = decode(payload)
    with args.file.open("x", encoding="ascii") as out:
        np.savetxt(out, data, delimiter=",", fmt=["%.8f","%d","%d","%d"],
                   header="time_s,ax_counts,ay_counts,az_counts")
    print("Saved", args.file, "%.1f Hz" % (9599 / data[-1,0]))
