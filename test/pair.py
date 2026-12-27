"""Regression test with two tinySA cabled together: the RF connector of an Ultra, or LOW of a basic, to the RF connector
of a second Ultra. A pad of 3 to 10 dB may be in it.

  python pair.py run COM21 COM16 results/ZS407/v1.4-366 [part ...]
  python pair.py run COM16 dg992 results/ZS405/v1.4-392 [part ...]
  python pair.py compare results/ZS407/v1.4-366 results/ZS407/v1.4-386 [part ...]

The first port is the unit under test. The second unit is its generator or its receiver, and must have the same firmware
in both runs that are compared. `dg992` in its place is CH2 of a Rigol DG992: only the source, up to 100 MHz, but with
exact modulation, two tones and harmonics. Parts:

  output    level of the unit under test as generator, over the whole range, and in steps
  sweep     its frequency sweep and its level sweep
  modulate  AM, FM and, only the Ultra, burst: depth, rate, width
  input     its reading of a real signal over the whole range, without and with the LNA
  lines     false lines next to a strong signal, with SPUR REMOVAL off and auto
  trigger   auto, normal and single on a burst signal
  measure   the MEASURE functions for a carrier: their markers, the values they show, and a picture of each
  am, fm    MEASURE AM and FM, at several depths and deviations. Only the DG992 modulates well enough to say what is right:
            with a tinySA as source the results can only be compared with those of another firmware
  linear    MEASURE LINEAR
  nf        the noise figure functions. The stored noise figure is as before at the end. Only for an Ultra
  high      Only when named, and only for a basic with its HIGH connector to the second unit: input, output, FM
  genscan   `scanraw` while it is a generator, without and with modulation. Only when named: firmware before V1.4390
            hangs until a restart
  calfail   LEVEL CAL without the CAL signal, and with a 30 MHz signal without harmonics: it must fail and change
            nothing. Only when named, and only for an Ultra

The unit under test shows its result in <dir>/*.json and *.png.
"""
import json
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image

import screentext
from regress import M, Run, log
from tinysa import Timeout

FREQS = [0.2, 1, 5, 10, 30, 100, 300, 500, 700, 790, 815, 830, 900, 1000, 1100, 1125, 1140, 1300, 1600, 1850, 2100, 2400,
         2700, 3000, 3300, 3600, 3900, 4200, 4390, 4410, 4700, 5000, 5300, 5700, 6200, 6800, 7200]
FREQS_BASIC = [0.2, 1, 5, 10, 30, 60, 100, 150, 200, 250, 290, 310, 330, 349]
LEVELS = (-20, -25, -31, -40, -47, -55, -63, -70, -78, -86, -94)
LEVELS_BASIC = (-7, -10, -16, -20, -25, -31, -40, -47, -55, -63, -70, -76)
FREQS_HIGH = [241, 300, 350, 433, 479, 481, 550, 600, 700, 800, 868, 915, 959]


class Pair:
    PARTS = ("output", "sweep", "modulate", "input", "lines", "trigger", "measure", "am", "fm", "linear", "nf")
    PARTS_DG992 = ("modulate", "input", "trigger", "measure", "am", "fm", "linear", "nf")

    def __init__(self, port, other, out):
        self.dut = Run(port, out)
        self.out = self.dut.out
        self.awg = other == "dg992"
        self.F = (50 if self.awg else 100) * M
        if self.awg:
            import dg992
            self.ref = dg992.Source()
        else:
            self.ref = Run(other, Path(out) / "other unit")
            assert self.ref.ultra, "the second unit must be an Ultra"

    def end(self):
        self.dut.end()
        self.ref.end()

    def generator(self, run, f, level, mode="low"):
        run.u.cmds("mode %s output" % mode, "sweep center %d" % int(f), "sweep span 0", "level %g" % level, "output on",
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
        ultra = self.dut.ultra
        for f in FREQS if ultra else FREQS_BASIC:
            self.dut.u.cmd("sweep center %d" % int(f * M))
            self.ref.u.cmd("rbw 300" if f > 2 else "rbw 10")        # the 0 Hz line
            time.sleep(0.15)
            res["-30 dBm @ %g MHz" % f] = self.peak(self.ref, int(f * M))
        for f in (100, 1500, 4000) if ultra else (100, 300):
            self.dut.u.cmd("sweep center %d" % (f * M))
            self.ref.u.cmd("rbw 10")
            for level in LEVELS if ultra else LEVELS_BASIC:
                self.ref.u.cmd("attenuate %d" % (20 if level > -20 else 0))
                self.dut.u.cmd("level %g" % level)
                time.sleep(0.15)
                res["%g MHz, level %d dBm" % (f, level)] = self.peak(self.ref, f * M, 2, 5000)
        self.dut.u.cmds("sweep center 100M", "level -20")
        time.sleep(0.5)
        self.dut.u.cmd("output off")
        time.sleep(0.5)
        res["output off, noise"] = self.peak(self.ref, 100 * M, 2, 5000)
        ok = 0
        for _ in range(5):                      # the second command comes while the first one is applied
            self.dut.u.cmds("output on", "level -20", "output off")
            time.sleep(0.5)
            ok += self.peak(self.ref, 100 * M, 1, 5000) < -80
        res["output off right after another command works, of 5"] = ok
        self.dut.u.cmds("output on", "resume")
        time.sleep(0.5)
        on = self.peak(self.ref, 100 * M, 1, 5000)
        self.dut.u.cmds("pause", "output off")
        time.sleep(0.5)
        res["output off works while paused"] = on > -30 and self.peak(self.ref, 100 * M, 1, 5000) < -80
        self.dut.u.cmds("output on", "resume")
        return res

    def high(self):
        """The HIGH connector of a basic: 240 to 960 MHz."""
        assert not self.dut.ultra, "only for a basic"
        res = {}
        u, r = self.dut.u, self.ref.u
        self.generator(self.ref, 433 * M, -30)
        u.cmds("mode high input", "rbw 300")
        for f in FREQS_HIGH:
            r.cmd("sweep center %d" % (f * M))
            time.sleep(0.15)
            res["input %d MHz" % f] = self.peak(self.dut, f * M)
        for f in (433, 868):
            r.cmd("sweep center %d" % (f * M))
            u.cmd("rbw 10")
            for level in (-20, -40, -60, -80):
                r.cmd("level %d" % level)
                time.sleep(0.15)
                res["input %d MHz, level %d dBm" % (f, level)] = self.peak(self.dut, f * M, 2, 5000)
        r.cmds("output off", "mode low input", "rbw 300", "attenuate 20", "spur auto")
        self.generator(self.dut, 433 * M, -10, "high")
        for f in FREQS_HIGH:
            u.cmd("sweep center %d" % (f * M))
            time.sleep(0.25)
            res["output -10 dBm @ %d MHz" % f] = self.peak(self.ref, f * M)
        for f in (433, 868):
            u.cmd("sweep center %d" % (f * M))
            for level in (5, 0, -5, -10, -15, -20, -25, -30, -38):
                u.cmd("level %d" % level)
                time.sleep(0.25)
                res["output %d MHz, level %d dBm" % (f, level)] = self.peak(self.ref, f * M)
        u.cmds("sweep center 433M", "level -10", "modulation freq 1000")
        for kind, span in (("nfm", 25000), ("wfm", 250000)):
            u.cmd("modulation " + kind)
            time.sleep(0.7)
            res["output %s, width Hz" % kind] = self.fm_width(433 * M, span)[0]
        u.cmd("modulation off")
        time.sleep(0.5)
        u.cmd("output off")
        time.sleep(0.5)
        res["output off, noise"] = self.peak(self.ref, 433 * M)
        return res

    def fm_width(self, f0, span, receiver=None):
        """The width in Hz of an FM signal, and its highest level."""
        receiver = receiver or self.ref
        receiver.u.cmds("sweep %d %d 145" % (f0 - M, f0 + M), "rbw 1", "sweeptime 0")
        p = 10 ** (receiver.scan(f0 - span // 2, f0 + span // 2, 145, 4) / 10)
        f = np.linspace(-span / 2, span / 2, len(p))
        mean = (p * f).sum() / p.sum()
        return float(np.sqrt((p * (f - mean) ** 2).sum() / p.sum())), float(10 * np.log10(p.max()))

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
        """The modulation of the unit under test, received by the second unit. With a DG992 the other way round: its
        modulation is exact, so the values must be right, which checks this test and the unit as a receiver."""
        res = {}
        source, receiver = (self.ref, self.dut) if self.awg else (self.dut, self.ref)
        u = source.u
        receiver.u.cmds("attenuate 10")
        self.generator(source, self.F, -30)
        if self.dut.ultra or self.awg:
            am = [("AM %d%% %d Hz" % (depth, freq), ("modulation depth %d" % depth, "modulation freq %d" % freq))
                  for depth, freq in ((50, 1000), (90, 400))]
            fm = [("FM %d Hz %d Hz" % (dev, freq), 3 * dev + 10000,
                   ("modulation deviation %d" % dev, "modulation freq %d" % freq, "modulation fm"))
                  for dev, freq in ((5000, 1000), (50000, 3000))]
        else:                                   # the depth and the deviation are fixed
            am = [("AM %d Hz" % freq, ("modulation freq %d" % freq,)) for freq in (1000, 400)]
            fm = [(kind + " 1000 Hz", span, ("modulation freq 1000", "modulation " + kind))
                  for kind, span in (("nfm", 25000), ("wfm", 250000))]
        for name, lines in am:
            u.cmds(*lines, "modulation am")
            time.sleep(0.7)
            x, t = self.zero_span(receiver, self.F, "100", 30)
            receiver.u.cmd("pause")
            v = 10 ** (x / 20)
            hi, lo = np.percentile(v, 97), np.percentile(v, 3)
            res[name + ", depth %"] = float(100 * (hi - lo) / (hi + lo))
            res[name + ", rate Hz"] = self.rate(v, t)
        for name, span, lines in fm:
            u.cmds(*lines)
            time.sleep(0.7)
            res[name + ", width Hz"], res[name + ", level"] = self.fm_width(self.F, span, receiver)
        if not self.dut.ultra and not self.awg:
            u.cmds("modulation off", "output off")
            return res
        u.cmds("modulation period 5m", "modulation ontime 1m", "modulation count 0", "modulation burst")
        time.sleep(0.7)
        x, t = self.zero_span(receiver, self.F, "300", 40)
        on = x > (x.max() + x.min()) / 2
        res["burst, on %"] = float(100 * on.mean())
        starts = np.nonzero(np.diff(on.astype(int)) == 1)[0]    # the start of the trace can be from the next sweep
        res["burst, rate Hz"] = float(1000 / (np.median(np.diff(starts)) * t[1])) if len(starts) > 1 else 0.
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
        u.cmd("modulation freq 1000")
        if self.dut.ultra:
            u.cmds("modulation depth 80", "modulation deviation 50000", "modulation period 5m", "modulation ontime 1m",
                   "modulation count 0")
        for mod in ("off", "am", "fm", "burst") if self.dut.ultra else ("off", "am", "nfm", "wfm"):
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
                if mod in ("fm", "wfm"):        # the levels do not show FM. The width of the others is chance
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
        for lna in (", lna off", ", lna on") if self.dut.ultra else ("",):
            u.cmds(*([lna[2:]] if lna else []), "attenuate 0" if lna == ", lna on" else "attenuate 10", "rbw 10")
            for f in [f for f in (FREQS if self.dut.ultra else FREQS_BASIC) if not self.awg or f <= 100]:
                if f == 5:
                    u.cmd("rbw 300")            # not at the lowest ones: the 0 Hz line
                self.ref.u.cmd("sweep center %d" % int(f * M))
                time.sleep(0.15)
                res["%g MHz%s" % (f, lna)] = self.peak(self.dut, int(f * M), 1)
        return res

    def lines(self):
        res = {}
        u = self.dut.u
        carriers = ((150, ((0, 900),)), (433, ((0, 900),)), (1210, ((900, 1500),)), (2450, ((1500, 3300),)),
                    (4100, ((3300, 5300),)), (5100, ((3300, 5300),)))
        if not self.dut.ultra:
            carriers = [(f, ((0, 350),)) for f in (20, 75, 100, 150, 330)]
        for carrier, bands in carriers:
            self.generator(self.ref, carrier * M, -30)
            for start, stop in bands:
                for spur in ("off", "auto" if self.dut.ultra else "on"):
                    u.cmds("rbw 850" if self.dut.ultra else "rbw 600", "attenuate 10", "spur " + spur)
                    n = 450 if self.dut.ultra else 290
                    x = np.maximum.reduce([self.dut.scan(max(start * M, 3 * M) + i * (stop - start) * M // (2 * n),
                                                         stop * M, n) for i in range(2)])
                    res["%d MHz, spur %s, %d to %d MHz" % (carrier, spur, start, stop)] = [round(float(y), 1) for y in x]
            log("lines", carrier)
        return res

    def trigger(self):
        res = {}
        u = self.dut.u
        self.generator(self.ref, self.F, -30)
        self.ref.u.cmds("modulation period 100m", "modulation ontime 20m", "modulation count 0", "modulation burst")
        time.sleep(0.7)
        u.cmds("attenuate 10", "sweep %d %d 145" % (self.F, self.F), "rbw 300", "sweeptime 0.05")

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

    # -- MEASURE ---------------------------------------------------------------------------------------------------
    def measure_one(self, name, line, right, own=(), sweeps=5, then=()):
        """One MEASURE function: its markers, and the values on the screen compared with the right answers: per value
        the lowest and the highest one. own: commands before it, then: after it, it resets the settings."""
        u = self.dut.u
        res = {}
        u.cmds(*own)
        u.cmds("resume", "measure " + line, *then)
        time.sleep(0.3)
        t = time.time()
        u.cmd("waitscan %d" % sweeps, 240)      # the picture shows complete sweeps
        t = (time.time() - t) / sweeps
        for m in u.cmd("marker").split("\n"):
            if len(m.split()) == 4:
                n, _, f, level = m.split()
                res["%s marker %s frequency" % (name, n)] = float(f)
                res["%s marker %s level" % (name, n)] = float(level)
        time.sleep(0.3)
        px = u.capture()
        Image.fromarray(px).save(self.out / ("measure %s.png" % name.replace("%", "")))
        shown = screentext.values(screentext.read(px))
        for k, v in shown.items():
            res["%s shows %s" % (name, k)] = v
        for k, (low, high) in right.items():
            res["%s: %s is %.4g to %.4g" % (name, k, low, high)] = low <= shown.get(k, -999) <= high
        log("measure", name, shown, "" if all(low <= shown.get(k, -999) <= high for k, (low, high) in right.items())
            else "WRONG, right is %s" % right, "%.1f s per sweep" % t)
        return res

    def measure_all(self, cases):
        """(name, command, right answers, commands of the source, own commands before it, and after it) per case."""
        res = {}
        self.generator(self.ref, self.F, -30)
        for name, line, right, source, own, *then in cases:
            self.dut.defaults()
            self.ref.u.cmds("modulation off", *source)
            time.sleep(0.3)
            res.update(self.measure_one(name, line, right, own, then=then))
            self.dut.u.cmd("measure off")
        self.ref.u.cmd("modulation off")
        return res

    def measure(self):
        """The functions for a carrier. The signals with harmonics and with two tones only from a DG992."""
        ultra = self.dut.ultra
        near = "sweep %d %d 290" % (self.F - 100000, self.F + 100000)
        self.generator(self.ref, self.F, -30)
        p = self.peak(self.dut, self.F, 4)      # its own reading of the carrier
        f = self.F // M
        res = self.measure_all([
            ("harmonic", "harmonic %dM" % f, {}, (), ()),
            ("snr", "snr %dM 100k" % f, {"SNR": (50, 75) if ultra else (30, 60)}, (), ()),
            # at -30 dBm the automatic attenuation is 0 or 8 dB by chance, and at 0 dB the carrier reads 5 dB low
            ("phase_noise", "phase_noise %dM 10k" % f, {}, (), (), "attenuate 10"),
            ("channel_power", "channel_power %dM 1M" % f, {"POWER": (p - 1.5, p + 1.5)}, (), ()),
            ("3db_width", "3db_width", {"WIDTH": (6000, 14000)}, (), (near, "rbw 10")),
            ("occupied_width", "occupied_width -20", {"WIDTH": (10000, 30000)}, (), (near, "rbw 10")),
            ("thd", "thd", {"THD": (0, 0.5)}, (), ("sweep %dM %dM" % (f / 2, 3.4 * f),))])
        if self.awg:
            res.update(self.tones())
        return res

    def tones(self):
        """Signals of the DG992 that have only one right answer for HARMONIC, THD and OIP3."""
        res = {}
        g = self.ref.u
        wide, off = (0.15, 2) if self.dut.ultra else (0.25, 3)      # the basic has steps of 0.5 dB
        for name, levels in (("21.2 %", {1: -30, 2: -45, 3: -50, 4: -55}), ("5.6 %", {1: -26, 3: -51})):
            g.harmonics(20 * M, levels)
            g.output(True)
            thd = 100 * sum(10 ** ((v - levels[1]) / 10) for n, v in levels.items() if n > 1) ** 0.5
            self.dut.defaults()
            r = self.measure_one("harmonic " + name, "harmonic 20M", {})
            for n, v in levels.items():         # a marker on each harmonic, with its level
                got = [r["harmonic %s marker %d level" % (name, m)] for m in range(1, 9)
                       if abs(r.get("harmonic %s marker %d frequency" % (name, m), 0) - n * 20 * M) < 1.5 * M]
                carrier = r.get("harmonic %s marker 1 level" % name, 0)     # its own error is in `input`
                r["harmonic %s: %d MHz is right" % (name, 20 * n)] = \
                    len(got) == 1 and abs(got[0] - carrier - v + levels[1]) < 2
            res.update(r)
            self.dut.u.cmd("measure off")
            self.dut.defaults()
            res.update(self.measure_one("thd " + name, "thd", {"THD": ((1 - wide) * thd, (1 + wide) * thd)},
                                        ("sweep 5M 105M",)))
            self.dut.u.cmd("measure off")
        # 6 x 5 MHz and 7 x 5 MHz are the two tones, 5 x and 8 x their products: OIP3 = left + (right - product) / 2
        for left, right, il, ir in ((-30, -30, -50, -50), (-30, -36, -50, -54)):
            g.harmonics(5 * M, {1: -55, 5: il, 6: left, 7: right, 8: ir})
            g.output(True)
            self.dut.defaults()
            a, b = left + (right - il) / 2, right + (left - ir) / 2
            res.update(self.measure_one("oip3 %d %d dBm" % (left, right), "oip3 30M 35M",
                                        {"OIP3": (a - off, a + off), "OIP3 right": (b - off, b + off)}))
            self.dut.u.cmd("measure off")
        for f1, f2 in ((19 * M, 20 * M), (19900000, 20 * M)):   # its own products: only with the LNA above the noise
            g.two_tones(f1, f2, -30)
            g.output(True)
            self.dut.defaults()
            res.update(self.measure_one("oip3 two tones %.1f MHz apart" % ((f2 - f1) / M), "oip3 %d %d" % (f1, f2),
                                        {"OIP3": (-35, 0), "OIP3 right": (-35, 0)}
                                        if self.dut.ultra or f2 - f1 < M else {}, then=("lna on",)))
            self.dut.u.cmd("measure off")
        g.reset()
        return res

    def am(self):
        """The basic measures AM from 3 kHz on. A tinySA makes AM and FM in a few steps per period: no known answer."""
        signals = [(30, 5000, ""), (80, 5000, ""), (80, 10000, "")]
        wide = 0.05 if self.dut.ultra else 0.12     # the basic: 3 kHz RBW, steps of 0.5 dB
        if self.awg:                            # with 10 dB as well: at 0 dB the gain control of the receiver can move
            signals += [(depth, 5000, how) for depth in (10, 50, 100) for how in ("", "attenuate 10")]
            signals += [(80, 500, "attenuate 10")] if self.dut.ultra else []
        return self.measure_all([(("am %d%% %d Hz %s" % (depth, rate, how)).strip(), "am %d %d" % (self.F, rate),
                                  {"DEPTH": (depth * (1 - wide) - 1, depth * (1 + wide) + 1)} if self.awg else {},
                                  ("modulation depth %d" % depth, "modulation freq %d" % rate, "modulation am"), (),
                                  *([how] if how else [])) for depth, rate, how in signals])

    def fm(self):
        signals = [(5000, 1000), (50000, 1000), (200000, 1000)]
        if self.awg:
            signals += [(3000, 1000), (10000, 1000), (20000, 2000), (100000, 2500), (500000, 1000)]
            signals += [(5000, 50), (50000, 5000), (50000, 20000)] if self.dut.ultra else []
        return self.measure_all([("fm %d Hz %d Hz" % (dev, rate), "fm %d %d %d" % (self.F, rate, dev),
                                  {"DEVIATION": (((0.8 if self.dut.ultra else 0.65) if dev < 5 * rate else 0.8) * dev,
                                                 1.1 * dev)} if self.awg else {},
                                  ("modulation deviation %d" % dev, "modulation freq %d" % rate, "modulation fm"), ())
                                 for dev, rate in signals])

    def linear(self):
        """LINEAR: the attenuator steps from 29 to 0 dB, one step per sweep, and the level must stay."""
        res = {}
        u = self.dut.u
        n = 60
        self.generator(self.ref, self.F, -30)
        u.cmds("sweep %d %d %d" % (self.F - 50000, self.F + 50000, n), "rbw 100", "resume", "measure linear")
        end = time.time() + 60
        x = np.array([-200.])
        while x.min() < -100 and time.time() < end:
            time.sleep(1)
            x = np.array([float(y) for y in u.cmd("data 1").split()])
        res["linear: steps done"] = int((x > -100).sum())
        x = x[x > -100]
        res["linear: range of the level in dB"] = float(x.max() - x.min()) if len(x) else 99.
        limit = 2 if self.dut.ultra else 3
        res["linear: the level stays within %d dB" % limit] = bool(len(x) == n and x.max() - x.min() < limit)
        Image.fromarray(u.capture()).save(self.out / "measure linear.png")
        log("measure linear", np.round(x[::6], 1))
        u.cmd("measure off")
        return res

    def nf(self):
        """The noise figure of the unit itself, without a signal: measured, stored, and then the error must be 0."""
        u = self.dut.u
        if not self.dut.ultra:
            return {}
        old = self.dut.config["nf"].split()[-1]
        res = self.measure_one("nf_tinysa", "nf_tinysa 100M", {"TINYSA NF": (3, 15)}, (), 40)
        nf = res.get("nf_tinysa shows TINYSA NF", 0)
        if 3 <= nf <= 15:
            try:
                res.update(self.measure_one("nf_store", "nf_store", {"TINYSA NF ERROR": (-1.5, 1.5)}, (), 40))
                res["nf_store: stores what it showed"] = abs(float(u.cmd("nf").split()[-1]) - nf) < 0.6
                res.update(self.measure_one("nf_validate", "nf_validate", {"TINYSA NF ERROR": (-1.5, 1.5)}, (), 40))
                res.update(self.measure_one("nf_amp", "nf_amp 20", {"GAIN": (20, 20)}, (), 40))
            finally:                            # the stored value as it was
                u.cmds("measure off", "nf " + old, "saveconfig")
        return res

    # -- LEVEL CAL -------------------------------------------------------------------------------------------------
    def calfail(self):
        """Without the CAL signal the LEVEL CAL must fail, and leave the calibration as it was. The second time the
        other unit gives a 30 MHz signal, without the harmonics of the CAL signal: this is seen when a part of the
        calibration is already new. Firmware before V1.4390 completes and stores a wrong calibration. The config is
        saved on the SD card first, and loaded from it when it did change."""
        if not self.dut.ultra:
            log("calfail: only for an Ultra, the basic cannot keep its config on a card")
            return {}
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
        for part in parts or (self.PARTS_DG992 if self.awg else self.PARTS):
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
    for part in parts or Pair.PARTS + ("high", "genscan", "calfail"):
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
                if part in ("measure", "am", "fm", "nf") and min(a.get(peak, 0), b.get(peak, 0)) < -75:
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
