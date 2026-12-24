"""Regression test with two tinySA Ultra, their RF connectors cabled together (a pad of 3 to 10 dB may be in it).

  python pair.py run COM21 COM16 results/ZS407/v1.4-366 [part ...]
  python pair.py compare results/ZS407/v1.4-366 results/ZS407/v1.4-386 [part ...]

The first port is the unit under test. The second unit is its generator or its receiver, and must have the same firmware
in both runs that are compared. Parts:

  output    level of the unit under test as generator, over the whole range, and in steps
  sweep     its frequency sweep and its level sweep
  modulate  AM, FM, burst: depth, rate, width
  input     its reading of a real signal over the whole range, without and with the LNA
  lines     false lines next to a strong signal, with SPUR REMOVAL off and auto
  trigger   auto, normal and single on a burst signal
  measure   the MEASURE functions: the markers they place, and a picture of each
  genscan   `scanraw` while it is a generator, without and with modulation. Only when named: firmware before V1.4390
            hangs until a restart
  calfail   LEVEL CAL without the CAL signal, and with a 30 MHz signal without harmonics: it must fail and change
            nothing. Only when named

The unit under test shows its result in <dir>/*.json and *.png.
"""
import json
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image

from regress import M, Run, log
from tinysa import Timeout

FREQS = [0.2, 1, 5, 10, 30, 100, 300, 500, 700, 790, 815, 830, 900, 1000, 1100, 1125, 1140, 1300, 1600, 1850, 2100, 2400,
         2700, 3000, 3300, 3600, 3900, 4200, 4390, 4410, 4700, 5000, 5300, 5700, 6200, 6800, 7200]


class Pair:
    PARTS = ("output", "sweep", "modulate", "input", "lines", "trigger", "measure")

    def __init__(self, port, other, out):
        self.dut = Run(port, out)
        self.ref = Run(other, Path(out) / "other unit")
        self.out = self.dut.out

    def end(self):
        self.dut.end()
        self.ref.end()

    def generator(self, run, f, level):
        run.u.cmds("mode low output", "sweep center %d" % int(f), "sweep span 0", "level %g" % level, "output on",
                   "resume")
        time.sleep(0.5)

    def peak(self, run, f, sweeps=2, width=100000):
        """The highest of a few points around f: the clocks of two units differ by some ppm."""
        width = min(width, f // 20) + int(f * 4e-6)
        return float(run.scan(max(f - width, 0), f + width, 7, sweeps).max())

    # -- the unit under test is the generator ----------------------------------------------------------------------
    def output(self):
        res = {}
        self.ref.u.cmds("rbw 300", "attenuate 10", "spur auto")
        self.generator(self.dut, 30 * M, -30)
        for f in FREQS:
            self.dut.u.cmd("sweep center %d" % int(f * M))
            self.ref.u.cmd("rbw 300" if f > 2 else "rbw 10")        # the 0 Hz line
            time.sleep(0.15)
            res["-30 dBm @ %g MHz" % f] = self.peak(self.ref, int(f * M))
        for f in (100, 1500, 4000):
            self.dut.u.cmd("sweep center %d" % (f * M))
            self.ref.u.cmds("rbw 10", "attenuate 0")
            for level in (-20, -25, -31, -40, -47, -55, -63, -70, -78, -86, -94):
                self.dut.u.cmd("level %g" % level)
                time.sleep(0.15)
                res["%g MHz, level %d dBm" % (f, level)] = self.peak(self.ref, f * M, 2, 5000)
        self.dut.u.cmds("sweep center 100M", "level -20", "output off")
        time.sleep(0.5)
        res["output off, noise"] = self.peak(self.ref, 100 * M, 2, 5000)
        return res

    def zero_span(self, run, f, rbw, ms, points=290):
        """The trace of one sweep at one frequency: levels in dBm against the time in ms."""
        u = run.u
        u.cmds("sweep %d %d %d" % (f, f, points), "rbw " + rbw, "sweeptime %g" % (ms / 1000), "resume")
        time.sleep(0.8 + 2.5 * ms / 1000)
        x = self.trace(run)
        return x, np.arange(len(x)) * ms / len(x)

    def trace(self, run):
        return np.array([float(y.split()[-1]) for y in run.u.cmd("trace 1 value").split("\n") if "value" in y])

    def sweep(self):
        res = {}
        u = self.dut.u
        r = self.ref.u
        r.cmds("rbw 300", "attenuate 10", "calc maxh")
        u.cmds("mode low output", "sweep start 100M", "sweep stop 110M", "level -30", "sweeptime 0.5", "output on", "resume",
               "sweep go")
        r.cmds("sweep 85M 125M 201", "resume")
        time.sleep(15)
        r.cmd("pause")
        x = self.trace(self.ref)
        f = np.linspace(85, 125, len(x))
        res["frequency sweep, lowest level inside"] = float(x[(f > 100.5) & (f < 109.5)].min())
        res["frequency sweep, highest level inside"] = float(x[(f > 100.5) & (f < 109.5)].max())
        # not the highest: the oscillator of the ZS405 jumps a few MHz for a moment now and then
        res["frequency sweep, level outside"] = float(np.percentile(x[(f < 95) | (f > 115)], 90))
        r.cmd("calc off")
        u.cmds("mode low output", "sweep center 100M", "sweep span 0", "level -60", "levelchange 30", "sweeptime 1",
               "output on", "resume", "sweep go")
        x, _ = self.zero_span(self.ref, 100 * M, "30", 3000)
        res["level sweep, lowest"] = float(np.percentile(x, 2))
        res["level sweep, highest"] = float(np.percentile(x, 98))
        res["level sweep, middle"] = float(np.median(x))
        u.cmd("levelchange 0")
        return res

    def modulate(self):
        res = {}
        u = self.dut.u
        self.ref.u.cmds("attenuate 10")
        self.generator(self.dut, 100 * M, -30)
        for depth, freq in ((50, 1000), (90, 400)):
            u.cmds("modulation depth %d" % depth, "modulation freq %d" % freq, "modulation am")
            time.sleep(0.7)
            x, t = self.zero_span(self.ref, 100 * M, "100", 30)
            self.ref.u.cmd("pause")
            v = 10 ** (x / 20)
            hi, lo = np.percentile(v, 97), np.percentile(v, 3)
            res["AM %d%% %d Hz, depth %%" % (depth, freq)] = float(100 * (hi - lo) / (hi + lo))
            res["AM %d%% %d Hz, rate Hz" % (depth, freq)] = self.rate(v, t)
        for dev, freq in ((5000, 1000), (50000, 3000)):
            u.cmds("modulation deviation %d" % dev, "modulation freq %d" % freq, "modulation fm")
            time.sleep(0.7)
            span = 3 * dev + 10000
            self.ref.u.cmds("sweep 99M 101M 145", "rbw 1", "sweeptime 0")
            p = 10 ** (self.ref.scan(100 * M - span // 2, 100 * M + span // 2, 145, 4) / 10)
            f = np.linspace(-span / 2, span / 2, len(p))
            mean = (p * f).sum() / p.sum()
            res["FM %d Hz %d Hz, width Hz" % (dev, freq)] = float(np.sqrt((p * (f - mean) ** 2).sum() / p.sum()))
            res["FM %d Hz %d Hz, level" % (dev, freq)] = float(10 * np.log10(p.max()))
        u.cmds("modulation period 5m", "modulation ontime 1m", "modulation count 0", "modulation burst")
        time.sleep(0.7)
        x, t = self.zero_span(self.ref, 100 * M, "300", 40)
        on = x > (x.max() + x.min()) / 2
        res["burst, on %"] = float(100 * on.mean())
        res["burst, rate Hz"] = self.rate(10 ** (x / 20), t)
        res["burst, level on"] = float(np.median(x[on]))
        res["burst, level off"] = float(np.median(x[~on]))
        u.cmds("modulation off", "output off")
        return res

    def rate(self, v, t):
        """The strongest frequency in Hz of the values v at the times t in ms."""
        n = 1 << 14
        s = np.abs(np.fft.rfft((v - v.mean()) * np.hanning(len(v)), n))
        return float(s.argmax() * len(v) / (t[-1] + t[1]) * 1000 / n)

    def genscan(self):
        """`scanraw` must come back with all its points while the unit is a generator, and leave its signal as it was."""
        res = {}
        u = self.dut.u
        self.ref.u.cmds("attenuate 10")
        self.generator(self.dut, 100 * M, -30)
        u.cmds("modulation depth 80", "modulation freq 1000", "modulation deviation 50000", "modulation period 5m",
               "modulation ontime 1m", "modulation count 0")
        for mod in ("off", "am", "fm", "burst"):
            u.cmd("modulation " + mod)
            for start, stop in ((100, 101), (300, 300)):
                time.sleep(0.7)
                before = self.signal()
                name = "%s, scanraw %d-%d MHz" % (mod, start, stop)
                t = time.time()
                try:
                    n = len(self.dut.scanraw(start * M, stop * M, 101))
                    u.sync()
                except (AssertionError, ValueError, Timeout) as e:
                    self.dut.left = True        # no more commands: they would wait for ever
                    raise RuntimeError("%s hangs the unit, restart it: %r" % (name, e))
                res[name + ": points"] = n
                time.sleep(0.7)
                after = self.signal()
                log("genscan", name, "%.2f s" % (time.time() - t - 0.7), np.round(before, 1), np.round(after, 1))
                ok = np.abs(after - before)[:3].max() < 3
                if mod == "fm":                 # the levels do not show FM. The width of the others is chance
                    ok = ok and 0.65 < after[3] / before[3] < 1.5 and after[3] > 15
                res[name + ": the signal is as before"] = bool(ok)
        u.cmds("modulation off", "output off")
        return res

    def signal(self):
        """Low, middle and high level of the 100 MHz signal in 30 ms, and its width in kHz."""
        x, _ = self.zero_span(self.ref, 100 * M, "300", 30)
        self.ref.u.cmds("sweep 99M 101M 145", "rbw 10", "sweeptime 0")
        p = 10 ** (self.ref.scan(100 * M - 150000, 100 * M + 150000, 61, 6) / 10)
        f = np.linspace(-150, 150, len(p))
        mean = (p * f).sum() / p.sum()
        return np.append(np.percentile(x, (5, 50, 95)), np.sqrt((p * (f - mean) ** 2).sum() / p.sum()))

    # -- the unit under test is the receiver -----------------------------------------------------------------------
    def input(self):
        u = self.dut.u
        self.generator(self.ref, 30 * M, -40)
        res = self.dut.scan_zero_span()
        for lna in ("off", "on"):
            u.cmds("lna " + lna, "attenuate 0" if lna == "on" else "attenuate 10", "rbw 10")
            for f in FREQS:
                if f == 5:
                    u.cmd("rbw 300")            # not at the lowest ones: the 0 Hz line
                self.ref.u.cmd("sweep center %d" % int(f * M))
                time.sleep(0.15)
                res["%g MHz, lna %s" % (f, lna)] = self.peak(self.dut, int(f * M), 1)
        return res

    def lines(self):
        res = {}
        u = self.dut.u
        for carrier, bands in ((150, ((0, 900),)), (433, ((0, 900),)), (1210, ((900, 1500),)), (2450, ((1500, 3300),)),
                               (4100, ((3300, 5300),)), (5100, ((3300, 5300),))):
            self.generator(self.ref, carrier * M, -30)
            for start, stop in bands:
                for spur in ("off", "auto"):
                    u.cmds("rbw 850", "attenuate 10", "spur " + spur)
                    n = 450
                    x = np.maximum.reduce([self.dut.scan(max(start * M, 3 * M) + i * (stop - start) * M // (2 * n),
                                                         stop * M, n) for i in range(2)])
                    res["%d MHz, spur %s, %d to %d MHz" % (carrier, spur, start, stop)] = [round(float(y), 1) for y in x]
            log("lines", carrier)
        return res

    def trigger(self):
        res = {}
        u = self.dut.u
        self.generator(self.ref, 100 * M, -30)
        self.ref.u.cmds("modulation period 100m", "modulation ontime 20m", "modulation count 0", "modulation burst")
        time.sleep(0.7)
        u.cmds("attenuate 10", "sweep 100M 100M 145", "rbw 300", "sweeptime 0.05")

        def trace():
            return self.trace(self.dut)

        u.cmds("trigger -50", "trigger normal", "resume")
        time.sleep(3)

        def triggered(x):                       # the trigger is in the middle of the trace
            n = len(x) // 2
            return bool(np.median(x[n + 4:n + 30]) > -50 > np.median(x[n - 30:n - 3]))

        first = []
        for _ in range(5):
            time.sleep(0.37)
            first.append(triggered(trace()))
        res["normal: traces with the start of the burst in the middle, of 5"] = sum(first)
        u.cmds("trigger -5")                    # above the signal: no new sweep
        time.sleep(1)
        a = trace()
        time.sleep(1)
        res["level above the signal: the trace stays"] = bool((a == trace()).all())
        u.cmds("trigger -50", "trigger single")
        time.sleep(1.5)
        a = trace()
        time.sleep(1)
        res["single: one trace with the burst"] = bool((a == trace()).all() and triggered(a))
        u.cmds("trigger auto")
        time.sleep(1)
        a = trace()
        time.sleep(0.6)
        res["auto: the trace changes"] = bool((a != trace()).any())
        return res

    MEASURE = [("harmonic 100M", None), ("snr 100M 100k", None), ("phase_noise 100M 10k", None),
               ("channel_power 100M 1M", None), ("3db_width", None), ("occupied_width -20", None), ("thd", None),
               ("am 100M 1k", ("modulation depth 80", "modulation freq 1000", "modulation am")),
               ("fm 100M 1k 5k", ("modulation deviation 5000", "modulation freq 1000", "modulation fm")),
               ("oip3 100M 101M", None)]

    def measure(self):
        res = {}
        u = self.dut.u
        self.generator(self.ref, 100 * M, -30)
        for line, modulation in self.MEASURE:
            name = line.split()[0]
            self.dut.defaults()
            self.ref.u.cmds(*(modulation or ("modulation off",)))
            if name in ("3db_width", "occupied_width", "thd"):
                u.cmds("sweep 50M 550M 450" if name == "thd" else "sweep 99.9M 100.1M 290")
            u.cmds("resume", "measure " + line)
            time.sleep(3)
            t = float(u.cmd("sweeptime").split("\n")[-1].strip("s \r").replace("m", "e-3"))
            time.sleep(max(2, 2.2 * t))
            u.cmd("waitscan 1", 60)             # the picture shows a complete sweep
            for m in u.cmd("marker").split("\n"):
                if len(m.split()) == 4:
                    n, _, f, level = m.split()
                    res["%s marker %s frequency" % (name, n)] = float(f)
                    res["%s marker %s level" % (name, n)] = float(level)
            Image.fromarray(u.capture()).save(self.out / ("measure " + name + ".png"))
            u.cmd("measure off")
            log("measure", name)
        return res

    # -- LEVEL CAL -------------------------------------------------------------------------------------------------
    def calfail(self):
        """Without the CAL signal the LEVEL CAL must fail, and leave the calibration as it was. The second time the
        other unit gives a 30 MHz signal, without the harmonics of the CAL signal: this is seen when a part of the
        calibration is already new. Firmware before V1.4390 completes and stores a wrong calibration. The config is
        saved on the SD card first, and loaded from it when it did change."""
        res = self.failing_cal("no signal")
        self.generator(self.ref, 30 * M, self.CAL_LEVEL)
        res.update(self.failing_cal("no harmonics"))
        self.ref.u.cmd("output off")
        return res

    CAL_LEVEL = -28.5                           # about the -35 dBm of the CAL signal, after the pad

    def failing_cal(self, how):
        self.dut.defaults()
        completes, before, after = self.dut.level_cal("calfail " + how + ".png")
        changed = {k: [before[k], after[k]] for k in before if before[k] != after[k]}
        for k, v in changed.items():
            log("CHANGED", k, "\n", v[0], "\n->\n", v[1])
        return {how + ": the LEVEL CAL fails": not completes,
                how + ": a failed LEVEL CAL changes nothing": not changed, how + ": changed": changed}

    def run(self, parts):
        for part in parts or self.PARTS:
            t = time.time()
            log(self.dut.version, "with", self.ref.version, part)
            self.dut.defaults()
            self.ref.defaults()
            self.dut.save(part, getattr(self, part)())
            log(part, "done in %.0f s" % (time.time() - t))


def compare(da, db, parts):
    da, db = Path(da), Path(db)
    ia, ib = (json.loads((d / "info.json").read_text(encoding="utf-8")) for d in (da, db))
    print("%s -> %s, %s" % (ia["version"], ib["version"], ib["hw"]))
    if ia["id"] != ib["id"]:
        print("NOT THE SAME UNIT")
    total = 0
    for part in parts or Pair.PARTS + ("genscan", "calfail"):
        fa, fb = da / (part + ".json"), db / (part + ".json")
        if not (fa.exists() and fb.exists()):
            continue
        a, b = (json.loads(f.read_text(encoding="utf-8")) for f in (fa, fb))
        diff = []
        for k in sorted(set(a) | set(b), key=lambda k: list(a).index(k) if k in a else 999):
            x, y = a.get(k), b.get(k)
            if k not in a or k not in b:
                diff.append("%s: %s -> %s" % (k, x, y))
            elif isinstance(x, list):           # a trace: only lines above the noise, and not one bin aside
                p, q = np.array(x), np.array(y)
                around = [np.maximum.reduce([np.roll(z, i) for i in (-1, 0, 1)]) for z in (p, q)]
                floor = np.median(p) + 10
                for i in np.nonzero(((q > floor) & (q > around[0] + 4)) | ((p > floor) & (p > around[1] + 4)))[0]:
                    diff.append("%s, point %d: %.1f -> %.1f dBm" % (k, i, p[i], q[i]))
            elif isinstance(x, bool) or not isinstance(x, (int, float)):
                if x != y or y is False:
                    diff.append("%s: %s -> %s" % (k, x, y))
            else:
                peak = k.replace("frequency", "level")          # a marker on the noise can be anywhere
                if part == "measure" and min(a.get(peak, 0), b.get(peak, 0)) < -75:
                    bad = False
                elif "frequency" in k and "sweep" not in k:
                    bad = abs(x - y) > 3e-4 * x + 2000
                elif any(w in k for w in ("%", "Hz,", "rate", "width")) and "level" not in k and "lna" not in k:
                    bad = abs(x - y) > 0.06 * abs(x) + 0.5
                else:
                    # -60: also where the generator is above its highest frequency; near 0 Hz: its own line
                    near = k.startswith(("0.2 MHz", "-30 dBm @ 0.2")) or part == "sweep" or k.startswith("fm marker")
                    bad = abs(x - y) > (4 if x < -60 or "outside" in k or "noise" in k else 2.5 if near else 1)
                if bad:
                    diff.append("%s: %.2f -> %.2f" % (k, x, y))
        total += len(diff)
        print("\n== %s: %d compared, %d different" % (part, len(a), len(diff)))
        print("\n".join(diff))
    return total


if __name__ == "__main__":
    if len(sys.argv) >= 5 and sys.argv[1] == "run":
        p = Pair(sys.argv[2], sys.argv[3], sys.argv[4])
        try:
            p.run(sys.argv[5:])
        finally:
            p.end()
        sys.exit(1 if p.dut.changed or p.ref.changed else 0)
    elif len(sys.argv) >= 4 and sys.argv[1] == "compare":
        sys.exit(1 if compare(sys.argv[2], sys.argv[3], sys.argv[4:]) else 0)
    else:
        print(__doc__)
        sys.exit(2)
