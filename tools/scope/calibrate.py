"""Offline microscope calibration. No serial writes and no motor commands."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent / "klipper"))
from extras import shaper_calibrate as kc, shaper_defs as kd

HZ, GAIN, SIZE = 25000, 32768, 2048
FAMILIES = ["zv", "mzv", "zvd", "ei", "2hump_ei", "3hump_ei"]


def spectrum(engine, name, raw):
    if raw.ndim != 2 or raw.shape[1] != 4 or len(raw) < 2 or not np.isfinite(raw).all():
        raise ValueError(f"{name}: expected finite time_s,ax,ay,az")
    dt = np.diff(raw[:, 0])
    fs = 1.0 / np.median(dt) if dt.min() > 0 else 0
    if fs < 800 or (raw[-1, 0] - raw[0, 0]) < 3 or np.max(abs(dt * fs - 1)) > .15:
        raise ValueError(f"{name}: need >=3s, >=800Hz, ordered timestamps without gaps")
    data = engine.process_accelerometer_data(name, raw)
    f = data.freq_bins
    band = (f >= 8) & (f <= 200)
    psd = data.psd_sum[band]
    peak = f[band][np.argmax(psd)]
    if psd.max() <= 12 * np.median(psd) or not 10 <= peak <= 150:
        raise ValueError(f"{name}: weak or out-of-range resonance, peak {peak:.1f}Hz")
    data.normalize_to_frequencies()
    return data, float(peak)


def taps(kind, freq):
    a, t = kd.init_shaper(kind, freq, kd.DEFAULT_DAMPING_RATIO)
    w = np.rint(np.array(a) * GAIN / sum(a)).astype(int)
    w[w.argmax()] += GAIN - w.sum()
    d = np.rint(np.array(t) * HZ).astype(int)
    if min(w) <= 0 or min(np.diff(d)) <= 0 or d[-1] >= SIZE:
        raise ValueError("invalid or too long for the DLC32 delay buffer")
    return list(zip(d.tolist(), w.tolist()))


def choose(samples):
    engine = kc.ShaperCalibrate(None)
    merged, peaks = None, []
    for name, raw in samples:
        data, peak = spectrum(engine, name, raw)
        peaks.append(peak)
        if merged is None:
            merged = data
        else:
            merged.add_data(data)
    # Klipper's stock minimum frequencies assume printer acceleration targets.
    # For low-frequency gantries allow slower candidates if their delay fits.
    options = dict(shapers=FAMILIES, scv=5., test_damping_ratios=[.03, .075, .1, .15])
    if min(peaks) < 25:
        # A shared 10 Hz search would produce overlong high-order filters.
        candidates = []
        for family, low in zip(FAMILIES, [10, 10, 14, 14, 21, 28]):
            result, _ = engine.find_best_shaper(
                merged, shapers=[family], shaper_freqs=(low, 150, .2), scv=5.,
                test_damping_ratios=options["test_damping_ratios"])
            candidates.append(result)
        best = min(candidates, key=lambda s: s.score)
    else:
        best, candidates = engine.find_best_shaper(merged, **options)
    if not np.isfinite(best.vibrs) or best.vibrs > .25:
        raise ValueError("poor fit, inspect modes and sensor mounting before use")
    return dict(peaks_hz=peaks, type=best.name, hz=round(float(best.freq), 3),
                klipper_vibrs=float(best.vibrs), smoothing=float(best.smoothing),
                taps=taps(best.name, best.freq),
                candidates=[dict(type=c.name, hz=round(float(c.freq), 3),
                                 klipper_vibrs=float(c.vibrs), smoothing=float(c.smoothing))
                            for c in candidates])


def profile(x, y):
    axes = [x["taps"], y["taps"]]
    centers = [(sum(t * a for t, a in k) + GAIN // 2) // GAIN for k in axes]
    tail = max(k[-1][0] + max(centers) - c for k, c in zip(axes, centers))
    if tail >= SIZE:
        raise ValueError("aligned kernels exceed delay history")
    fields = ["V1"]
    for k in axes:
        fields.append(str(len(k)))
        fields.extend(str(n) for pair in k for n in pair)
    return dict(x=x, y=y, delay_ms=max(centers) * 1000 / HZ, tail_ms=tail * 1000 / HZ,
                command="$IS=" + ",".join(fields))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for key in ("x", "y"):
        cli.add_argument("--" + key, nargs="+", required=True, type=Path)
    cli.add_argument("--out", type=Path, default=Path("profile.json"))
    args = cli.parse_args()
    if set(p.resolve() for p in args.x) & set(p.resolve() for p in args.y):
        cli.error("use independent X and Y captures")
    def fit(paths):
        return choose((p.name, np.loadtxt(p, delimiter=",", comments="#")) for p in paths)
    result = profile(fit(args.x), fit(args.y))
    args.out.write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf-8")
    for axis in ("x", "y"):
        a = result[axis]
        print(axis.upper(), a["type"], a["hz"], "Hz; measured peaks", a["peaks_hz"])
    print("Common delay %.2f ms, tail %.2f ms" % (result["delay_ms"], result["tail_ms"]))
    print(result["command"])


if __name__ == "__main__":
    main()
