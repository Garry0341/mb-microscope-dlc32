"""Regression and residual test using synthetic inputs, never hardware."""
import argparse
import csv
import json
from pathlib import Path
import subprocess
import tempfile
import numpy as np
import calibrate as c


def impact(f, seed):
    rng = np.random.default_rng(seed)
    time = np.arange(9600) / 1600
    data = rng.normal(0, .012, size=(len(time), 3))
    for start in [.47, 1.31, 2.29, 3.45, 4.56, 5.34]:
        t = time[time >= start] - start
        for freq, amp, direction in [(f, 1., [1, .23, .15]), (1.81*f, .35, [.4, .65, .2])]:
            wave = amp * np.exp(-.047*2*np.pi*freq*t) * np.sin(2*np.pi*freq*t)
            data[-len(t):] += np.outer(wave, direction)
    return np.column_stack((time, data))


def motion(length, speed, accel):
    # Independent continuous trapezoid reference, constant 100 pulses/mm.
    ramp = min(speed / accel, np.sqrt(length / accel))
    total = ramp + length / (accel*ramp)
    n = round(length * 100)
    def pos(t):
        if t < ramp:
            return .5 * accel * t*t
        if total - t < ramp:
            return length - .5 * accel * (total-t)**2
        return accel * ramp * (t - ramp/2)
    raw = []
    t, prev = 0., float(n)
    while t < total:
        end = min(t+.004, total)
        while end < total and (pos(end)-pos(t))*100 < 1.25:
            end = min(end+.004, total)
        left = float(np.float32(n - 100*pos(end))) if end != total else 0.
        raw.append(f"{n} {n} 0 0 {n} {prev} {left} {end-t}")
        prev, t = left, end
    # Exact crossing times of a half step. Baseline has no FIR or extra settling time.
    d = (np.arange(n) + .5)/100
    r = .5*accel*ramp*ramp
    rising = np.sqrt(2*d/accel)
    falling = total - np.sqrt(2*(length-d)/accel)
    times = np.where(d < r, rising, np.where(d > length-r, falling, ramp/2+d/(ramp*accel)))
    return "\n".join(raw) + "\n0 0 0 0 0 0 0 0\n", times, total


def residual(times, end, freq, damping):
    # Exact response to position steps of a unity-DC-gain second-order plant.
    # Complex coefficient gives vibration envelope in micrometres at end.
    z = damping
    pole = 2*np.pi*freq * complex(-z, np.sqrt(1-z*z))
    return 10 * (1 - 1j*z/np.sqrt(1-z*z)) * np.exp(pole*(end-times)).sum()


def run(exe, stepper, output):
    output.mkdir(exist_ok=True, parents=True)
    natural = [47, 31]  # intentionally synthetic
    for bad in ("noise", "missing", "zero", "short"):
        x = impact(41, 3)
        if bad == "noise":
            x[:, 1:] = np.random.default_rng(42).normal(size=(len(x),3))
        if bad == "missing": x = np.delete(x, 2100, axis=0)
        if bad == "zero": x[:, 1:] = 0
        if bad == "short": x = x[:400]
        try:
            c.spectrum(c.kc.ShaperCalibrate(None), bad, x)
        except ValueError:
            continue
        raise AssertionError(bad)
    fitted = []
    for axis,f in zip("XY", natural):
        data = [(axis+str(i), impact(f*drift, i)) for i, drift in enumerate((.94,1.,1.06))]
        best = c.choose(data)
        assert np.allclose(best["peaks_hz"], np.array([.94,1.,1.06])*f, atol=1.1)
        fitted.append(best)
    result = c.profile(*fitted)
    print([(x["type"],x["hz"],x["peaks_hz"]) for x in fitted], result["delay_ms"], result["tail_ms"])
    tests = [(length,speed,accel) for length in (20,50,110)
             for speed,accel in ((80,1300),(120,1800),(150,2400))]
    moves = [motion(*case) for case in tests]
    rows = []
    with tempfile.TemporaryDirectory(dir=output) as tmp:
        file = Path(tmp) / "steps.bin"
        settings = result.pop("command")[4:]
        subprocess.run([str(exe.resolve()), settings, str(file)], check=True,
                       input="".join(m[0] for m in moves), text=True)
        with file.open("rb") as source:
            for case, (_, baseline, duration) in zip(tests, moves):
                count = int.from_bytes(source.read(4), "little")
                steps = np.frombuffer(source.read(3*count), np.int8).reshape(-1, 3)
                assert np.all(steps >= 0) and np.array_equal(steps.sum(0), [len(baseline),len(baseline),0])
                end = count/c.HZ
                assert abs(end-duration-result["tail_ms"]/1000) < .0001
            assert not source.read(1)
        subprocess.run([str(stepper.resolve()), settings, str(file)], check=True,
                       input="".join("%d %d %d\n" % t for t in tests), text=True)
        with file.open("rb") as source:
            high = np.fromfile(source, dtype="<f8", count=4*8801).reshape(2,2,8801)
            comparison = []
            for i, axis in enumerate("XY"):
                duration, baseline = high[0,i,0], high[0,i,1:]
                end, times = high[1,i,0], high[1,i,1:]
                for drift in (.90,.95,1,1.05,1.10):
                    for z in (.03,.06,.1):
                        f = natural[i]*drift
                        before = 1.25*abs(residual(baseline,end,f,z))
                        after = 1.25*abs(residual(times,end,f,z))
                        comparison.append([axis,f,z,duration,end,before,after])
                values=np.array([r[-2:] for r in comparison if r[0]==axis])
                print(axis,'200/9000/5000 synthetic RMS at equal time',np.sqrt(np.mean(values**2,axis=0)),
                      'improved',np.sum(values[:,1]<values[:,0]),'of',len(values))
            with (output/'highspeed.csv').open('w',newline='') as hs:
                w = csv.writer(hs)
                w.writerow(['axis','Hz','damping','raw_s','shaped_s','raw_equal_time_um','shaped_end_um'])
                w.writerows(comparison)
            for case in tests:
                n = case[0]*100
                actual = np.fromfile(source, dtype="<f8", count=4*(n+1)).reshape(2,2,n+1)
                for i, axis in enumerate("XY"):
                    duration, baseline = actual[0,i,0], actual[0,i,1:]
                    end, times = actual[1,i,0], actual[1,i,1:]
                    assert abs(end-duration-result["tail_ms"]/1000) < .002
                    assert np.diff(times).min() >= 1/c.HZ - 1e-10
                    for drift in (.65, .75, .90, .95, 1., 1.05, 1.10, 1.25, 1.35, 1.81):
                        for z in (.03,.06,.1):
                            f = natural[i] * drift
                            un = abs(residual(baseline,duration,f,z))
                            same = abs(residual(baseline,end,f,z))
                            shaped = abs(residual(times,end,f,z))
                            rows.append([axis,*case,drift,f,z,un,same,shaped])
            assert not source.read(1)
    with (output/"simulation.csv").open("w", newline="") as file:
        w = csv.writer(file)
        w.writerow(["axis","mm","mm_s","mm_s2","freq_multiplier","Hz","damping","raw_end_um","raw_equal_time_um","shaped_end_um"])
        w.writerows(rows)
    result["synthetic_only"] = True
    for axis in "XY":
        values = np.array([r[-3:] for r in rows if r[0]==axis and .90 <= r[4] <= 1.10])
        stress = np.array([r[-3:] for r in rows if r[0]==axis and not .90 <= r[4] <= 1.10])
        other = np.sqrt(np.mean(stress**2,axis=0))
        worse = int((stress[:,2] > stress[:,1]).sum())
        print(axis, "out of band", other, "worse", worse, "/", len(stress))
        rms = np.sqrt(np.mean(values**2,axis=0))
        wins = int((values[:,2] < values[:,1]).sum())
        print(axis, "RMS um raw / equal / shaped", rms, "wins at equal time", wins, "/", len(values))
        result[axis.lower()].update(rms_um=rms.tolist(), wins=wins, cases=len(values),
                                    stress_rms_um=other.tolist(), worse=worse, stress_cases=len(stress))
        assert rms[2] < .5 * rms[1]
    (output/"simulation.json").write_text(json.dumps(result,indent=2), encoding="utf-8")


if __name__ == "__main__":
    args = argparse.ArgumentParser()
    args.add_argument("exe", type=Path)
    args.add_argument("stepper", type=Path)
    args.add_argument("output", type=Path)
    options = args.parse_args()
    run(options.exe, options.stepper, options.output)
