"""Regression test of the tinySA firmware on a real unit, against a run with an earlier firmware on the same unit.

  python regress.py run COM21 results/ZS407/v1.4-366 [part ...]
  python regress.py compare results/ZS407/v1.4-366 results/ZS407/v1.4-383 [part ...]

Cabling: CAL to RF (Ultra) or LOW to HIGH (basic), a pad or combiner of a few dB may be in it. Both runs need the same
cabling. The unit is left with its startup preset. Parts:

  tune      Ultra: LO, IF, divider and correction of every tuning step, for many frequencies and settings: identical
  gen       Ultra: the same as signal generator: identical
  console   the replies of the console commands: identical, numbers that are measured within a tolerance
  screens   the menus, forms and keypads: identical pixels
  level     levels of the CAL signal and its harmonics, attenuator, LNA, RBW, noise: within a tolerance
  speed     scan times
  checks    errors of earlier firmware that can be tested without other instruments: must all be True
  restart   the board, its IF and its default range are recognized at every start
  selftest  the self test, before and after the other parts. Any result but "pass" stops the run, the unit stays on that
            screen: look at selftest.png and find the cause before anything else is done with the unit
  sd        Ultra with an SD card: saves, reads and loads files, and removes the files it made. With regress.cmd of this
            folder on the card also a command file (LOAD CMD)
  cal       Ultra with an SD card, only when named: LEVEL CAL, then the config from before it back from the card. If that
            fails, precal.cfg stays on the card: STORAGE > LOAD CONFIG

`compare` prints the differences: "-" is the first run, "+" the second. A difference can be intended: look at every one.
"""
import difflib
import json
import re
import sys
import time
from pathlib import Path

import numpy as np
import serial
from PIL import Image

import screentext
from tinysa import Timeout, TinySA

M = 1000000
FREQS = [0.1, 0.5, 1, 1.9, 2.1, 5, 10, 21, 30, 48, 72, 96, 100, 144, 200, 266.95, 300, 355.78, 356.1, 400, 433, 486.8,
         500, 533.91, 600, 651, 700, 712.5, 750, 799, 801, 830, 850, 880, 900, 962, 966, 975, 984, 988, 1000, 1060,
         1070, 1080, 1200, 1400, 1603.6, 1700, 1799, 1801, 2000, 2139, 2200, 2399, 2401, 2500, 2700, 2900, 2930, 3000,
         3140, 3200, 3500, 3800, 4000, 4200, 4390, 4410, 4470, 4500, 4700, 4800, 4890, 5000, 5230, 5290, 5310, 5400,
         5600, 6000, 6290, 6310, 6500, 6800, 7000, 7200, 7290, 7360, 7380, 7500, 8000, 9000, 10000, 12000]


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


class NotPassed(Exception):
    pass


class Run:
    left = False                                # the unit stays on the screen of a self test that did not pass
    changed = False                             # a setting in the config is not what it was before the run

    def __init__(self, port, out):
        self.out = Path(out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.u = TinySA(port)
        self.version = self.u.version()
        self.ultra = "tinySA4" in self.u.cmd("version")
        if not self.ultra:
            self.u.width, self.u.height, self.u.menu_min = 320, 240, 7
        self.debug = "LO=" in self.u.cmd("scan 100000000 100001000 2", 20)
        self.set_debug(False)
        self.u.cmds("mode low input", "sweep 0 2000M")
        self.had_ultra = not self.ultra or self.u.cmd("sweep").split()[1] == "2000000000"
        self.config = self.stored()
        self.defaults()
        self.save("info", {"version": self.version, "ultra": self.ultra, "id": self.u.serial_number,
                           "hw": self.u.cmd("version").split("\n")[-1], "time": time.strftime("%Y-%m-%d %H:%M:%S")})

    def save(self, name, data):
        (self.out / (name + ".json")).write_text(json.dumps(data, indent=1), encoding="utf-8", newline="\n")

    def defaults(self):
        """The factory settings, without the start-up preset: a known state for every part. The defaults do not include
        the external gain; ENABLE ULTRA is in the config, off in a new unit."""
        if self.ultra:
            self.u.cmds("ui on", "ultra on")
        self.u.cmds("abort off", "recall defaults", "ext_gain 0", "caloutput off", "pause")

    CONFIG = ("leveloffset", "if1", "ircal", "nf", "freq_corr", "correction low", "correction lna", "correction ultra",
              "correction ultra_lna", "correction direct", "correction direct_lna", "correction harm",
              "correction harm_lna", "correction out", "correction out_direct", "correction out_adf",
              "correction out_mixer", "correction high", "correction out_high", "vbat_offset", "color")

    def stored(self):
        """The settings in the config: LOAD DEFAULTS does not touch them, so this script must not change them."""
        res = {c: re.sub(r", active .*", "", self.u.cmd(c)) for c in self.CONFIG}   # ircal active: new at every start
        if self.ultra:                              # no command shows ULTRASTART, the status panel does
            self.u.cmd("menu")
            time.sleep(0.5)
            panel = screentext.read(self.u.capture()[:, :60], 0, 280)
            res["ULTRASTART"] = " ".join(re.findall(r"Ultra: *\S*", " ".join(panel))) or "auto"
        return res

    def end(self):
        if self.left:
            self.u.close()
            return
        for c, now in self.stored().items():
            if now != self.config[c]:
                self.changed = True
                log("THIS SCRIPT CHANGED A STORED SETTING:", c, "\n", self.config[c], "\n->\n", now)
        self.u.cmd("ext_gain 0")
        if not self.had_ultra:
            self.u.cmd("ultra off")
        self.set_debug(False)
        self.u.cmds("mode low input", "caloutput off", "load 0", "resume")
        self.u.close()

    # -- the menus -------------------------------------------------------------------------------------------------
    def keypad_open(self, px=None):
        """Is a keypad on the screen: its keys are light grey from the left edge."""
        px = self.u.capture() if px is None else px
        h, w = px.shape[:2]
        return px[h // 4 - h // 16, 6:w // 5].mean() > 180

    def item(self, item, count):
        """Touch a button of an open menu that opens another menu or a keypad, until it did: one missed touch in the
        INTERNALS and the next one changes a setting, ULTRASTART is where the next menu has DEBUG FREQ."""
        def column():
            return self.u.capture()[:, -80:].astype(int)
        before = column()
        for _ in range(3):
            self.u.menu_item(item, count)
            if (np.abs(column() - before) > 60).any(axis=2).sum() > 200:
                return
        raise RuntimeError("button %d of %d opens nothing" % (item, count))

    def internals(self):
        """CONFIG > MORE > EXPERT CONFIG > INTERNALS, with its access code when it asks for it."""
        if self.keypad_open():                      # the code must not go into another keypad
            self.u.keypad_back()
        self.u.cmd("menu 10 9 9")
        time.sleep(0.4)
        assert not self.keypad_open(), "a keypad where the EXPERT CONFIG menu must be"
        self.item(12, 13)
        if self.keypad_open():
            self.u.cmd("text 5432")
            time.sleep(0.6)

    def set_debug(self, on):
        """DEBUG FREQ: a line for every tuning step."""
        if on == self.debug:
            return
        for _ in range(2):
            self.internals()
            self.item(10, 11)                   # MORE
            self.item(8, 9)                     # MORE
            self.u.menu_item(1, 9)              # DEBUG FREQ
            self.u.raw("pause", timeout=5)
            self.u.sync()
            if ("LO=" in self.u.cmd("scan 100000000 100001000 2", 20)) == on:
                self.debug = on
                return
        raise RuntimeError("DEBUG FREQ does not switch " + ("on" if on else "off"))

    # -- the parts -------------------------------------------------------------------------------------------------
    @staticmethod
    def tune_lines(reply):
        return [re.sub(r"\s+", " ", x) for x in reply.split("\n") if "LO=" in x]

    def tune(self):
        if not self.ultra:
            return
        self.set_debug(True)
        res = {}
        # RBW in kHz, spur removal, other settings, their undo
        configs = [("850", "off", [], []), ("850", "auto", [], []), ("850", "on", [], []),
                   ("300", "auto", [], []), ("300", "on", [], []), ("30", "off", [], []), ("30", "auto", [], []),
                   ("30", "on", [], []), ("3", "auto", [], []),
                   ("850", "auto", ["lna on"], ["lna off"]),
                   ("300", "auto", ["attenuate 20"], ["attenuate auto"])]
        for rbw, spur, more, undo in configs:
            self.u.cmds("rbw " + rbw, "spur " + spur, *more)
            span = int(float(rbw) * 500)
            name = " ".join(["rbw", rbw, "spur", spur] + more)
            log("tune", name)
            for f in FREQS:
                f = int(f * M)
                res["%s @ %d" % (name, f)] = self.tune_lines(self.u.cmd("scan %d %d 2" % (f, f + span), 30))
            self.u.cmds(*undo)
        self.u.cmds("rbw 300", "spur auto")
        for start, stop, points in ((99, 104, 5), (2390, 2410, 5), (965, 990, 6), (7360, 7380, 5)):
            key = "sub steps %d-%d" % (start, stop)
            res[key] = self.tune_lines(self.u.cmd("scan %d %d %d" % (start * M, stop * M, points), 60))
        self.u.cmds("rbw auto", "spur auto")
        self.save("tune", res)

    def gen(self):
        if not self.ultra:
            return
        self.set_debug(True)
        res = {}
        self.u.raw("mode low output")
        self.u.raw("sweep span 0")
        for level in (-30, -80):
            self.u.raw("level %d" % level)
            log("gen level", level)
            for f in FREQS:
                if 0.1 <= f <= 7290 and (level == -30 or f in (30, 900, 3000, 5000)):
                    lines = self.tune_lines(self.u.raw("sweep center %d" % int(f * M)).replace("ch> ", ""))
                    res["level %d @ %d" % (level, int(f * M))] = lines[-1:]
        self.u.raw("mode low input", timeout=3)
        self.u.raw("pause", timeout=5)
        self.u.sync()
        self.save("gen", res)

    CONSOLE = [
        "help", "sweep", "sweep start 10M", "sweep", "sweep stop 200M", "sweep", "sweep center 100M", "sweep span 20M",
        "sweep", "sweep cw 30M", "sweep", "sweep 1M 2M 145", "sweep", "sweep 5M 1M", "sweep", "sweep nonsense",
        "sweep 1M 2M 3 4 5", "sweep 10M 20M 11", "frequencies", "scan 1M 2M", "scan 2M 1M", "scan 1M 2M 1", "scan",
        "scan 1M 2M 5 1", "sweep", "hop 1M 2M 5 1", "hop 1M 2M 250k 1", "sweep",
        "rbw 0.2", "rbw", "rbw 1", "rbw", "rbw 3", "rbw", "rbw 10", "rbw", "rbw 30", "rbw", "rbw 100", "rbw",
        "rbw 300", "rbw", "rbw 600", "rbw", "rbw 850", "rbw", "rbw 5", "rbw", "rbw nonsense", "rbw auto", "rbw",
        "attenuate 0", "attenuate", "attenuate 12", "attenuate", "attenuate 31", "attenuate", "attenuate 99",
        "attenuate", "attenuate auto", "attenuate",
        "ext_gain 10", "ext_gain", "ext_gain -3.5", "ext_gain", "ext_gain 0", "ext_gain", "ext_gain 200", "ext_gain",
        "spur", "spur on", "spur off", "spur auto", "spur nonsense", "lna", "lna on", "attenuate", "lna off",
        # "avoid auto" also switches DEBUG AVOID on or off, which spoils the self test: always an even number of times
        "avoid", "avoid dump", "avoid auto", "avoid auto", "agc", "agc 3", "agc auto", "lna2", "lna2 4", "lna2 auto",
        "if", "if 1070.5M", "if", "if 0", "if", "if1", "ircal", "ultra", "ultra_start", "direct", "actual_freq",
        "freq_corr", "leveloffset", "leveloffset nonsense 1", "leveloffset low", "zero", "nf",
        "correction", "correction low", "correction lna", "correction ultra", "correction ultra_lna",
        "correction direct", "correction direct_lna", "correction harm", "correction harm_lna", "correction out",
        "correction out_direct", "correction out_adf", "correction out_mixer", "correction high", "correction out_high",
        "trace", "trace dBuV", "trace", "trace dBmV", "trace", "trace V", "trace", "trace W", "trace", "trace dBm",
        "trace", "trace scale 5", "trace reflevel -20", "trace", "trace scale auto", "trace reflevel auto", "trace",
        "trace 2 on", "trace", "trace 2 copy 1", "trace 2 freeze", "trace", "trace 1 subtract 2", "trace",
        "trace 1 subtract off", "trace 2 off", "trace", "trace 9", "trace nonsense",
        "calc", "calc minh", "calc", "calc maxh", "calc", "calc maxd", "calc", "calc aver4", "calc", "calc aver16",
        "calc", "calc aver", "calc", "calc quasi", "calc", "calc off", "calc", "calc 2 maxh", "calc 2 off",
        "calc nonsense",
        "trigger", "trigger normal", "trigger", "trigger -50", "trigger", "trigger single", "trigger", "trigger auto",
        "trigger", "trigger external", "trigger", "trigger auto", "trigger nonsense",
        "marker 1 off", "marker", "marker 1 on", "marker 1 15M", "marker 2 on", "marker 2 delta 1", "marker 2 noise on",
        "marker 2 noise off", "marker 2 trace 1", "marker 1 tracking on", "marker 1 tracking off", "marker 2 off",
        "marker 9", "marker nonsense",
        "channel", "measure", "measure harmonic 30M", "measure off", "measure snr 30M 100k", "measure off",
        "measure phase_noise 30M 100k", "measure off", "measure channel_power 30M 1M", "measure off",
        "measure 3db_width", "measure occupied_width", "measure off", "measure nonsense",
        "sweeptime 1", "sweeptime", "sweeptime 0", "repeat 3", "repeat 1", "line", "line -50", "line off",
        "status", "resume", "status", "pause", "status", "wait", "wait 1", "waitscan 1", "pause",
        "caloutput", "caloutput 30", "caloutput 15", "caloutput 10", "caloutput 4", "caloutput 3", "caloutput 2",
        "caloutput 1", "caloutput off", "caloutput nonsense",
        "mode", "mode low output", "mode", "level -50", "level", "level 99", "levelchange 10", "levelchange 0",
        "levelchange", "output", "output off", "output nonsense", "modulation", "modulation am", "modulation fm",
        "modulation freq 1000", "modulation deviation 5000", "modulation depth 50", "modulation burst",
        "modulation period 1m", "modulation ontime 100u", "modulation count 5", "modulation period", "modulation off",
        "modulation ctcss", "modulation nonsense", "sweep center 100M", "sweep span 10M", "sweep", "sweeptime 2",
        "sweeptime", "mode low input", "caloutput off", "pause", "sweep",
        "recall nonsense", "load", "load 9", "save", "save 9", "sd_list", "sd_read", "sd_read nofile.xyz", "sd_delete",
        "sd_delete nofile.xyz", "usbdisk", "fwupdate", "ui", "ui off", "ui", "ui on", "ui nonsense", "refresh",
        "text", "menu", "time", "dac", "sweep_voltage", "vbat_offset", "color", "deviceid",
        "abort", "abort nonsense", "nonsense", "remark hello", "selftest", "data", "data 9", "capture ?"]
    MEASURED = ("trace 1 value", "marker", "sweeptime")

    def console(self):
        res = []
        self.u.cmds("sweep 0 900M 101")
        for line in self.CONSOLE:
            if line == "capture ?":             # binary
                continue
            t = time.time()
            try:
                reply = self.u.cmd(line, 25)
            except Timeout as e:
                reply = "TIMEOUT " + str(e)
                self.u.sync()
            res.append([line, reply, round(time.time() - t, 3)])
        self.save("console", res)

    # name, menu path or None, touches after it [(item, count)], state commands before it
    MENUS_ULTRA = [
        ("preset", "2"), ("preset store", "2 9"), ("frequency", "3"), ("rbw", "3 7"),
        ("vbw", "3 8"), ("level", "4"), ("ref level", "4 1"), ("attenuate", "4 3"), ("unit", "4 4"),
        ("trigger", "4 7"), ("trigger level", "4 7 5"), ("trace", "5"), ("trace select", "5 1"), ("calc", "5 4"),
        ("trace math", "5 6"), ("trace to trace", "5 7"), ("display", "6"), ("sweep points", "6 6"),
        ("sweep accuracy", "6 7"), ("lock display", "6 9"), ("marker", "7"), ("modify markers", "7 1"),
        ("marker ops", "7 2"), ("search marker", "7 3"), ("marker select", "7 1 1"), ("measure", "8"),
        ("measure more", "8 8"), ("noise figure", "8 8 6"), ("storage", "9"), ("storage more", "9 9"),
        ("sd card icon", "9 9 3"), ("config", "10"), ("touch", "10 1"), ("level cal", "10 3"),
        ("level cal normal", "10 3 1"), ("level cal harmonic", "10 3 2"), ("date time", "10 8"),
        ("config more", "10 9"), ("connection", "10 9 7"), ("serial speed", "10 9 7 3"), ("level correction", "10 9 8"),
        ("output level", "10 9 8 2"), ("input curves", "10 9 8 3"), ("output curves", "10 9 8 4"),
        ("expert config", "10 9 9"), ("harmonic", "10 9 9 5"), ("mode", "11"), ("multi band", "3 6")]   # MULTI BAND is on after the last one
    # keypads: menu path, item and number of buttons of the menu it is in
    KEYPADS_ULTRA = [
        ("start", "3", 1, 11), ("span", "3", 4, 11), ("ref level", "4 1", 2, 3), ("attenuation", "4 3", 2, 3),
        ("ext gain", "4", 5, 9), ("trigger interval", "4 7", 8, 11), ("trigger level", "4 7 5", 1, 6), ("sweep time", "6", 5, 10), ("peak", "7 3", 10, 11),
        ("freq corr", "10 9 9", 6, 13), ("nf", "10 9 9", 8, 13)]

    MENUS_BASIC = [
        ("preset", "2"), ("preset store", "2 8"), ("frequency", "3"), ("rbw", "3 6"), ("level", "4"),
        ("ref level", "4 1"), ("attenuate", "4 3"), ("unit", "4 4"), ("trigger", "4 6"), ("trace", "5"),
        ("trace select", "5 1"), ("calc", "5 4"), ("trace math", "5 6"), ("trace to trace", "5 7"), ("display", "6"),
        ("sweep points", "6 6"), ("sweep accuracy", "6 7"), ("marker", "7"), ("modify markers", "7 1"),
        ("marker ops", "7 2"), ("search marker", "7 3"), ("marker select", "7 1 1"), ("measure", "8"),
        ("measure more", "8 8"), ("config", "9"), ("touch", "9 1"), ("level cal", "9 3"), ("dfu", "9 7"),
        ("config more", "9 8"), ("connection", "9 8 6"), ("serial speed", "9 8 6 3"), ("level correction", "9 8 7"),
        ("expert config", "9 8 9"), ("mode", "10")]
    KEYPADS_BASIC = [
        ("start", "3", 1, 9), ("span", "3", 4, 9), ("ref level", "4 1", 2, 3), ("attenuation", "4 3", 2, 3),
        ("ext gain", "4", 5, 8), ("sweep time", "6", 5, 9), ("trigger interval", "4 6", 7, 8),
        ("sample rep", "9", 6, 9), ("correct frequency", "9 8 9", 8, 9)]

    def screens(self):
        (self.out / "screens").mkdir(exist_ok=True)

        def shot(name):
            Image.fromarray(self.u.capture()).save(self.out / "screens" / (name + ".png"))

        self.u.cmds("sweep 0 900M 101", "pause")
        for name, path in self.MENUS_ULTRA if self.ultra else self.MENUS_BASIC:
            self.u.cmd("menu " + path)
            time.sleep(0.4)
            shot("menu " + name)
            self.u.cmd("menu")
            time.sleep(0.2)
        if self.ultra:
            self.internals()
            shot("menu internals")
            self.item(10, 11)
            shot("menu internals more")
            self.item(8, 9)
            shot("menu internals more more")
            self.u.cmd("menu")
        self.defaults()
        for name, path, item, count in self.KEYPADS_ULTRA if self.ultra else self.KEYPADS_BASIC:
            self.u.cmd("menu " + path)
            time.sleep(0.4)
            self.u.menu_item(item, count)
            px = self.u.capture()
            Image.fromarray(px).save(self.out / "screens" / ("keypad " + name + ".png"))
            if self.keypad_open(px):
                self.u.keypad_back()
            self.u.cmd("menu")
            time.sleep(0.2)
        self.u.raw("menu 10 4" if self.ultra else "menu 9 4")       # no prompt before the touch
        shot("version")
        self.u.touch(self.u.width // 2, self.u.height // 2)
        self.u.sync()
        self.u.cmd("mode low output")
        time.sleep(0.6)
        shot("generator")
        self.u.cmd("modulation burst" if self.ultra else "modulation wfm")
        time.sleep(0.6)
        shot("generator modulation")
        if not self.ultra:
            self.u.cmd("modulation off")
            for mode in ("high output", "high input"):
                self.u.cmd("mode " + mode)
                time.sleep(0.6)
                shot(mode)
        self.u.cmds("modulation off", "mode low input", "caloutput off", "pause")
        self.save("screens", sorted(p.name for p in (self.out / "screens").glob("*.png")))

    def scan(self, start, stop, points, sweeps=1):
        """Levels in dBm, averaged as power."""
        total = np.zeros(points)
        for _ in range(sweeps):
            reply = self.u.cmd("scan %d %d %d 2" % (start, stop, points), 60)
            total += 10 ** (np.array([float(x.split()[0]) for x in reply.split("\n") if x.strip()]) / 10)
        return 10 * np.log10(total / sweeps)

    def scanraw(self, start, stop, points):
        """Levels in dBm of one `scanraw`: never with option 2 or 3, that repeats until a touch."""
        s = self.u.s
        s.reset_input_buffer()
        s.write(b"scanraw %d %d %d\r" % (start, stop, points))
        buf = b""
        end = time.time() + 30
        while not buf.endswith(b"ch> ") and time.time() < end:
            buf += s.read(65536)
        d = buf[buf.index(b"{") + 1:buf.rindex(b"}")]
        assert len(d) == 3 * points, "scanraw: %d bytes" % len(d)
        return np.array([d[i + 1] + 256 * d[i + 2] for i in range(0, len(d), 3)]) / 32 - (174 if self.ultra else 128)

    def level(self):
        res = {}
        u = self.u
        u.cmds("attenuate 0", "caloutput 30", "rbw 30", "spur auto")
        harmonics = (1, 2, 3, 5, 9, 13, 17, 21, 23, 25, 27, 29, 31, 33, 35, 41, 49, 57, 67, 77, 87, 97) if self.ultra \
            else (1, 2, 3, 5, 7, 9, 11)
        for lna in (("lna off", "lna on") if self.ultra else ("",)):
            if lna:
                u.cmd(lna)
            for n in harmonics:
                f = 30 * M * n
                res["%s harmonic %d" % (lna, n)] = float(self.scan(f - 20000, f + 20000, 5, 5).max())
        if self.ultra:
            u.cmds("lna off", "attenuate 0")
        log("level: attenuator and RBW")
        for att in (0, 1, 2, 4, 8, 16, 31) if self.ultra else (0, 1, 2, 4, 8, 16, 30):
            u.cmd("attenuate %d" % att)
            res["attenuate %d" % att] = float(self.scan(29.98 * M, 30.02 * M, 5, 5).max())
        u.cmd("attenuate 10")
        for rbw in (0.2, 1, 3, 10, 30, 100, 300, 600, 850) if self.ultra else (3, 10, 30, 100, 300, 600):
            u.cmd("rbw %g" % rbw)
            k = rbw * 1000
            x = self.scan(30 * M - 5 * k, 30 * M + 5 * k, 51, 2)
            p = 10 ** (x / 10)
            res["rbw %g peak" % rbw] = float(x.max())
            res["rbw %g width kHz" % rbw] = float(p.sum() / p.max() * 10 * rbw / 50)
        log("level: noise")
        u.cmds("caloutput off", "rbw 100", "attenuate 0")
        bands = (50, 200, 420, 610, 760, 900, 1300, 1900, 2700, 3500, 4600, 5200, 6100, 7100) if self.ultra \
            else (50, 150, 250, 330)
        for lna in (("lna off", "lna on") if self.ultra else ("",)):
            if lna:
                u.cmd(lna)
            for f in bands:
                res["%s noise %d MHz" % (lna, f)] = float(10 * np.log10(np.mean(
                    10 ** (self.scan((f + 7) * M, (f + 11) * M, 41, 4) / 10))))
        self.save("level", res)

    def speed(self):
        res = {}
        for rbw, start, stop, points in (("auto", 0, 900 * M, 450), ("850", 0, 100 * M, 290), ("100", 0, 10 * M, 290),
                                         ("30", 88 * M, 108 * M, 290 if self.ultra else 145), ("3", 30 * M, 31 * M, 145)):
            if not self.ultra:
                stop, points = min(stop, 350 * M), min(points, 290)
            self.u.cmd("rbw " + rbw)
            times = []
            for _ in range(4):
                t = time.time()
                self.u.cmd("scan %d %d %d" % (start, stop, points), 90)
                times.append(time.time() - t)
            res["scan rbw %s, %d to %d MHz, %d points" % (rbw, start // M, stop // M, points)] = round(min(times[1:]), 3)
        self.save("speed", res)

    def selftest(self):
        """All tests must pass. At any other result everything stops: the unit is left on that screen, the picture is
        saved, and nothing is measured on. The unit waits there for a touch: never touch it to skip the test."""
        u = self.u
        n = 14 if self.ultra else 12
        u.cmd("resume")
        u.cmd("selftest 0", 20)
        end = time.time() + 300
        res = {}
        while time.time() < end:
            time.sleep(8 if self.ultra else 3)
            try:
                px = u.capture(40)
            except Timeout:
                continue
            res = self.test_list(px, n)
            if res.pop(str(n + 1)):             # the line "Touch screen to continue": the unit waits
                break
        Image.fromarray(px).save(self.out / "selftest.png")
        self.save("selftest", res)
        bad = ["%s: %s" % x for x in res.items() if x[1] != "pass"]
        if bad or len(res) != n:
            self.left = True
            raise NotPassed("SELF TEST NOT PASSED, see %s\n%s" % (self.out / "selftest.png", ", ".join(bad)))
        u.touch(u.width // 2, u.height // 2)

    def test_list(self, px, n):
        """The colour of the word "Test" in every line of the list, and of the hint line below it."""
        colours = {"pass": (0, 252, 0), "critical": (248, 0, 248) if self.ultra else (248, 64, 64),
                   "FAIL": (248, 128, 128), "waiting": (0, 0, 248)}
        res = {}
        for i in range(n + 1):
            word = px[50 + 13 * i:61 + 13 * i, 55:79].astype(int)
            count = {k: (np.abs(word - c).max(axis=2) < 9).sum() for k, c in colours.items()}
            best = max(count, key=count.get)
            res[str(i + 1)] = best if count[best] > 15 else None
        return res

    # -- SD card ---------------------------------------------------------------------------------------------------
    NAME = "regress"
    made = {}

    def files(self, pattern="*.*"):
        return dict(x.rsplit(" ", 1) for x in self.u.cmd("sd_list " + pattern).split("\n") if re.match(r".+ \d+$", x))

    def sd_save(self, item, ext):
        """STORAGE > button `item`: the size of the new file, or None. Its name goes in self.made: the name of this
        script, or the date and time when AUTO NAME is on. `text` without an open keypad would change a setting."""
        before = self.files()
        self.u.cmd("menu 9")
        time.sleep(0.3)
        self.u.menu_item(item, 10)
        time.sleep(3.5)                         # the message with the file name
        new = set(self.files()) - set(before)
        if not new:
            self.u.cmd("text " + self.NAME)
            time.sleep(3.5)
            new = set(self.files()) - set(before)
        if len(new) != 1 or not list(new)[0].endswith("." + ext):
            log("SAVE", ext, "made", sorted(new))
            return None
        self.made[ext] = new.pop()
        return int(self.files()[self.made[ext]])

    def sd_read(self, name):
        """The bytes of a file: `sd_read` sends its size and then the contents."""
        s = self.u.s
        size = int(self.files()[name])
        s.reset_input_buffer()
        s.write(b"sd_read " + name.encode() + b"\r")
        head = len(b"sd_read ") + len(name) + 2 + 4
        buf = b""
        end = time.time() + 20
        while len(buf) < head + size + 4 and time.time() < end:
            buf += s.read(65536)
        assert int.from_bytes(buf[head - 4:head], "little") == size, "sd_read: other size"
        return buf[head:head + size]

    def sd_load(self, item, ext):
        """STORAGE > button `item`: touch our file in the browser."""
        names = list(self.files("*." + ext))
        index = names.index(self.made[ext])
        assert index < 30, "not on the first page"
        self.u.cmd("menu 9")
        time.sleep(0.3)
        self.u.menu_item(item, 10)
        time.sleep(0.5)
        self.u.touch(160 * (index // 10) + 60, 30 * (index % 10) + 15)

    def sd_clean(self):
        """Removes the files this script made, and what an earlier run left under its own name."""
        for name in (set(self.files(self.NAME + ".*")) | set(self.made.values())) - {"regress.cmd"}:
            self.u.cmd("sd_delete " + name)
        self.made = {}

    def sd(self):
        """Saves and loads files, and removes only those it made."""
        if not self.ultra or "no card" in self.u.cmd("sd_list"):
            log("sd: no card")
            return
        res = {}
        u = self.u
        self.sd_clean()
        before = self.files()
        u.cmds("sweep 88M 108M 101", "rbw 100", "trace 2 on")
        saved = u.cmd("sweep")
        for item, ext in ((5, "bmp"), (6, "prs"), (7, "cfg"), (8, "csv")):
            res["size " + ext] = self.sd_save(item, ext)
        res["other files unchanged"] = {k: v for k, v in self.files().items() if k not in self.made.values()} == before
        csv = self.sd_read(self.made["csv"]).decode("latin-1")
        lines = [x for x in csv.replace("\r", "").split("\n") if x.strip()]
        res["csv lines"] = len(lines)
        res["csv first column"] = [lines[0].split(",")[0], lines[-1].split(",")[0]]
        bmp = self.sd_read(self.made["bmp"])
        px = np.frombuffer(bmp[122:], dtype="<u2").reshape(u.height, u.width)[::-1]
        rgb = np.stack([(px >> 11) << 3, ((px >> 5) & 63) << 2, (px & 31) << 3], axis=-1).astype(np.uint8)
        (self.out / "screens").mkdir(exist_ok=True)
        Image.fromarray(rgb).save(self.out / "screens" / "sd capture.png")
        u.cmds("sweep 10M 20M 51", "rbw 30")
        self.sd_load(2, "prs")
        time.sleep(2)
        u.sync()
        res["settings loaded"] = u.cmd("sweep") == saved and "100kHz" in u.cmd("rbw")
        u.cmd("pause")
        self.sd_load(1, "bmp")
        time.sleep(1.5)
        shown = u.capture()
        res["capture shown"] = float((np.abs(shown.astype(int) - rgb) > 8).any(axis=2).mean()) < 0.01
        u.touch(u.width // 2, u.height // 2)
        u.sync()
        self.sd_clean()
        res["files removed"] = self.files() == before
        if "regress.cmd" not in before:
            log("sd: no test/regress.cmd on the card, copy it with USB DISK to test LOAD CMD")
        elif int(re.search(r"-(\d+)-g", self.version).group(1)) > 407:  # before, a waitscan hung, and the next console
            res["command file"] = self.sd_script()                      # command crashed the tinySA: not tried
        self.save("sd", res)

    def sd_script(self):
        """Runs regress.cmd: its marker shows how far it is, the console must answer all the time."""
        u = self.u
        self.defaults()
        u.cmds("sweep 0 100M 101", "marker 1 on", "marker 1 5")
        self.made["cmd"] = "regress.cmd"
        self.sd_load(3, "cmd")
        del self.made["cmd"]
        start = time.time()
        times = {}
        while time.time() < start + 20 and 40 not in times:
            times.setdefault(int(re.search(r"^1 (\d+) ", u.cmd("marker"), re.M).group(1)), time.time() - start)
        u.sync()
        data = [float(x) for x in u.cmd("data 0").split()]
        ok = [x for x in times if x >= 10] == [10, 20, 30, 40] and u.cmd("sweep") == "29000000 31000000 101"
        return {"steps": ok, "wait 3 takes 3 s": ok and 2.5 < times[30] - times[20] < 4.5,
                "a sweep during waitscan": len(data) == 101 and max(data[48:53]) > max(data[:20]) + 20}

    # -- LEVEL CAL -------------------------------------------------------------------------------------------------
    def level_cal(self, picture):
        """One LEVEL CAL: did it complete, and the stored settings before and after it. The config is saved on the SD
        card first, and loaded from it when it did change."""
        u = self.u
        assert "no card" not in u.cmd("sd_list"), "a LEVEL CAL needs an SD card to keep the config"
        self.NAME = "precal"                    # left on the card when the config could not be restored
        assert "precal.cfg" not in self.files(), "precal.cfg is still on the card: load it with LOAD CONFIG, delete it"
        before = self.stored()
        assert self.sd_save(7, "cfg"), "the config is not saved: no LEVEL CAL"
        px = None
        try:
            u.cmd("resume")
            u.raw("menu 10 3 1 2", quiet=3, timeout=5)
            end = time.time() + 300
            while px is None and time.time() < end:
                try:
                    px = u.capture(30)          # answered when the LEVEL CAL waits for a touch
                except Timeout:
                    time.sleep(3)
            if px is not None:
                Image.fromarray(px).save(self.out / picture)
        finally:                                # whatever happened: the config as it was
            u.touch(u.width // 2, u.height // 2)
            time.sleep(3)
            u.sync()
            after = self.stored()
            if after != before or px is None:
                self.sd_load(4, "cfg")
                time.sleep(4)
                u.sync()
            assert self.stored() == before, "THE CONFIG IS NOT RESTORED: it is on the card as " + self.made["cfg"]
            self.sd_clean()
        assert px is not None, "no end screen of the LEVEL CAL"
        # the message lines at the end: red when it failed, green when it completed
        red = (np.abs(px[196:236, 20:240].astype(int) - (248, 128, 128)).max(axis=2) < 9).sum()
        return bool(red <= 100), before, after

    def cal(self):
        """LEVEL CAL, and the stored config back from the SD card. Only when asked for by name."""
        if not self.ultra:
            log("cal: only for the Ultra, the basic cannot keep its config")
            return
        completes, _, after = self.level_cal("cal.png")
        lines = "\n".join(after[k] for k in ("leveloffset", "if1", "ircal")).split("\n")
        self.save("cal", {"completes": completes,
                          "after": [x.replace("leveloffset ", "") for x in lines if not x.startswith("usage")]})

    # -- errors of the past ----------------------------------------------------------------------------------------
    def key(self, column, row):
        """Touch a key of the numeric keypad."""
        w, h = self.u.width, self.u.height
        self.u.touch(int((column + 0.5) * w / 4), int((row + 0.5) * (h - 32) / 4))

    def checks(self):
        """Errors that were in a released firmware: True when the firmware does it right. Every check here was seen to
        fail on the firmware with the error (V1.4366), or its comment says why not."""
        u = self.u
        res = {}
        levels = 9 if self.ultra else 8                             # buttons in the LEVEL menu

        def start_keypad():
            u.cmd("menu 3")
            time.sleep(0.4)
            u.menu_item(1, 11 if self.ultra else 9)                 # START

        start_keypad()                                              # `text` changes the setting of the last keypad:
        assert self.keypad_open(), "no START keypad"                # START, and not one that stays in the config
        u.keypad_back()
        u.cmd("menu")
        old = u.cmd("sweep")
        u.cmd("text 1")                                             # no keypad is open
        res["text without a keypad changes nothing"] = u.cmd("sweep") == old
        u.cmd("menu 3 1")                                           # what a PC program does: START, then its value
        u.cmd("text 7M")
        res["menu and text set a value"] = u.cmd("sweep").split()[0] == "7000000"
        start_keypad()
        res["text without a keypad leaves the next keypad open"] = bool(self.keypad_open())
        if self.keypad_open():
            u.keypad_back()
        u.cmd("menu")
        self.defaults()

        u.cmd("menu 4")
        time.sleep(0.4)
        u.menu_item(2, levels)                                      # SCALE/DIV: 5, then 500 four times
        assert self.keypad_open(), "no SCALE/DIV keypad"
        self.key(2, 2)
        for _ in range(3):
            self.key(2, 0)
        full = u.capture()[-32:]
        self.key(2, 0)
        try:
            res["the 500 key stops at a full keypad"] = bool((np.abs(full.astype(int) - u.capture()[-32:]) < 9).all())
            self.key(3, 0)                                          # n: closes the keypad
            u.cmd("menu")
        except Timeout:                                             # V1.4366 on the basic: hangs here
            res["the 500 key stops at a full keypad"] = False
            self.reconnect()
            u = self.u
        self.defaults()

        if self.ultra:
            u.cmd("menu 10")
            time.sleep(0.4)
            u.menu_item(7, 10)                                      # BRIGHTNESS
            assert u.capture()[141:145, 170:290].min() > 200, "no BRIGHTNESS screen"
            u.touch(40, 100)
            try:
                left = "Command timeout" not in u.cmd("rbw 30", 25)
            except Timeout:
                left = False
            res["a touch leaves BRIGHTNESS"] = left                 # up to V1.4385: only the jog button
            if not left:
                self.reconnect()
                u = self.u
            self.defaults()

            def offset():
                return float(re.search(r"direct_output (-?[\d.]+)", u.cmd("leveloffset")).group(1))
            old = offset()
            u.cmd("leveloffset direct output %.1f" % (old + 1))
            res["leveloffset direct output"] = abs(offset() - old - 1) < 0.06
            if offset() != old:
                u.cmd("leveloffset direct_output %.1f" % old)

        u.cmd("caloutput 30")
        res.update(self.scan_zero_span())
        if self.ultra:
            res.update(self.wide_step())
        self.defaults()

        u.cmds("sweep 0 100M 101", "marker 1 on")                   # up to V1.4405 not in the first half step and the
        right = 0                                                   # last one and a half
        for f, point in ((200000, 0), (550000, 1), (50200000, 50), (98700000, 99), (100000000, 100), (100600000, 7)):
            u.cmd("marker 1 7")
            u.cmd("marker 1 %d" % f)
            right += re.search(r"^1 (\d+) ", u.cmd("marker"), re.M).group(1) == str(point)
        res["a marker at every frequency of the sweep"] = right == 6
        self.defaults()

        u.raw("menu 10 4" if self.ultra else "menu 9 4")            # the version screen waits for a touch
        reply = u.raw("rbw 30", quiet=25, timeout=25)
        res["prompt after a Command timeout"] = "Command timeout" in reply and reply.endswith("ch> ")
        u.touch(u.width // 2, u.height // 2)
        u.sync()
        self.defaults()

        number = int(re.search(r"-(\d+)-g", self.version).group(1))
        if number > 407:                                            # before, only a touch stopped it: not tried
            res["a command stops a repeating scanraw"] = self.scanraw_repeat()
        if number >= 377:                                           # before, this wrote outside a table: not tried
            u.cmd("resume")
            u.cmd("selftest 0 99")
            time.sleep(4)
            res["selftest 0 99 is refused"] = "waiting" not in self.test_list(u.capture(), 12).values()
            u.sync()
        if self.ultra and number >= 385:                            # before, DEBUG AVOID made self test 1 "Critical"
            u.cmds("resume", "avoid auto")
            u.cmd("selftest 0 1", 20)
            end = time.time() + 40
            while time.time() < end:
                time.sleep(4)
                px = u.capture(40)
                state = self.test_list(px, 14)
                if state["15"]:                                     # waits for a touch
                    break
            res["the self test switches DEBUG AVOID off"] = state["1"] == "pass"
            if state["1"] != "pass":
                Image.fromarray(px).save(self.out / "selftest.png")
                self.left = True
                raise NotPassed("SELF TEST 1 NOT PASSED after avoid auto, see %s" % (self.out / "selftest.png"))
            u.touch(u.width // 2, u.height // 2)
            u.sync()
        for name, ok in res.items():
            log("ok   " if ok else "WRONG", name)
        self.save("checks", res)

    def scan_zero_span(self):
        """`scan` and `scanraw` while the sweep is at zero span: up to V1.4385 every point was at the start frequency.
        Needs a signal at 30 MHz, without it there is no result."""
        def signal():                                               # is it in the middle of the scan
            res = []
            for x in (self.scan(29900000, 30100000, 11), self.scanraw(29900000, 30100000, 11)):
                res.append(bool(x[4:7].max() > x[:2].max() + 20))
            return res

        self.u.cmds("sweep 0 100M 101", "attenuate 10", "rbw 30")
        if not all(signal()):
            log("no signal at 30 MHz: no zero span check")
            return {}
        self.u.cmds("sweep 30M 30M 100", "resume")
        time.sleep(1.5)
        self.u.cmd("pause")
        res = dict(zip(("scan after a zero span sweep", "scanraw after a zero span sweep"), signal()))
        self.u.cmd("sweep 0 100M 101")                              # not left at zero span: later scans would suffer
        return res

    def wide_step(self):
        """A step that needs hundreds of sub steps, as a sweep of 0 to 6 GHz with 50 points has: up to V1.4404 the outer
        ones were at wrong frequencies. The first point is 20 to 140 MHz, the old firmware measured 73 to 87 MHz of it.
        Needs a signal at 30 MHz, without it there is no result."""
        self.u.cmds("sweep 0 100M 101", "attenuate 10", "rbw auto")
        cal = self.scan(29900000, 30100000, 11).max()
        wide = self.scan(80000000, 200000000, 2)[0]
        log("30 MHz: %.1f dBm, in a step of 120 MHz: %.1f dBm" % (cal, wide))
        self.u.cmd("sweep 0 100M 101")
        if cal < -60:
            log("no signal at 30 MHz: no wide step check")
            return {}
        return {"a wide step finds a signal at its edge": bool(wide > cal - 6)}

    def scanraw_repeat(self):
        """`scanraw` with option 2 repeats until something is sent, which must still run as a command."""
        s = self.u.s
        s.reset_input_buffer()
        s.write(b"scanraw 29000000 31000000 101 2\r\n")             # the \n must not stop it
        buf = b""
        end = time.time() + 1.5
        while time.time() < end:
            buf += s.read(65536)
        s.write(b"sweep\r")
        end = time.time() + 5
        while not re.search(rb"}ch> sweep\r\n\d+ \d+ \d+\r\nch> $", buf) and time.time() < end:
            buf += s.read(65536)
        ok = time.time() < end and buf.count(b"}{") > 2
        if not ok:
            self.reconnect()
            self.defaults()
        return ok

    def reconnect(self):
        """Restart the unit and open its console again."""
        u = self.u
        port = u.s.port
        u.s.write(b"reset\r")
        time.sleep(1)
        u.close()
        for _ in range(40):
            time.sleep(0.5)
            try:
                self.u = TinySA(port)
                break
            except (serial.SerialException, Timeout):
                pass
        self.u.width, self.u.height, self.u.menu_min = u.width, u.height, u.menu_min
        self.debug = False

    def restart(self, times=6):
        """The unit must recognize itself at every start: version, IF and default range."""
        seen = []
        for _ in range(times):
            self.reconnect()
            hw = self.u.cmd("version").split("\n")[-1].strip()      # before V1.4385 this identified the board again
            self.defaults()
            seen.append([self.u.cmd("sweep"), hw, self.u.cmd("if").split("\n")[-1].strip()])
            log("restart", seen[-1])
        self.save("restart", seen)

    # the self test first: no use to measure on a unit that does not pass; and last: did this script leave something behind
    PARTS = ("selftest", "console", "screens", "checks", "sd", "tune", "gen", "level", "speed", "restart", "selftest")

    def run(self, parts):
        for part in parts or self.PARTS:
            log(self.version, part)
            t = time.time()
            self.defaults()
            getattr(self, part)()
            if self.debug:
                self.set_debug(False)
            log(part, "done in %.0f s" % (time.time() - t))


# -- compare -----------------------------------------------------------------------------------------------------------
def normal(text):
    """Without what differs between any two runs: versions, builds, times."""
    text = re.sub(r"v1\.\d+-\d+-g[0-9a-f]+\S*", "<version>", text)
    text = re.sub(r"(Build Time|time).*", r"\1", text)
    return re.sub(r"[0-9]{4}/[0-9]+/[0-9]+[ T]*[0-9:]*", "<date>", text)


def numbers_close(a, b, tolerance):
    pat = r"-?\d+\.\d+(?:e[+-]?\d+)?"
    if re.sub(pat, "#", a) != re.sub(pat, "#", b):
        return False
    return all(abs(float(x) - float(y)) <= tolerance for x, y in zip(re.findall(pat, a), re.findall(pat, b)))


def compare_part(part, da, db, a, b):
    """The differences as text lines, and how many things were compared."""
    diff = []
    if part in ("tune", "gen"):
        for k in sorted(set(a) | set(b)):
            if a.get(k) != b.get(k):
                diff.append(k)
                for x, y in zip(a.get(k) or [""], b.get(k) or [""]):
                    if x != y:
                        diff += ["    - " + x, "    + " + y]
        return diff, len(a)
    if part == "console":
        fixed = False
        blocks = difflib.SequenceMatcher(None, [x[0] for x in a], [x[0] for x in b], False).get_matching_blocks()
        pairs = [(a[m.a + i], b[m.b + i]) for m in blocks for i in range(m.size)]
        if len(pairs) < max(len(a), len(b)):
            print("console: %d commands are only in one of the runs" % (len(a) + len(b) - 2 * len(pairs)))
        for (la, ra, _), (lb, rb, _) in pairs:
            ra, rb = normal(ra), normal(rb)
            if re.match("trace (scale|reflevel)", la):
                fixed = "auto" not in la
            elif la.startswith("trace dB") or la in ("trace V", "trace W"):
                fixed = False
            if la == "trace" and not fixed:     # the automatic reference level depends on the signal
                ra, rb = (re.sub(r"-?\d+\.\d+", "#", x) for x in (ra, rb))
            if ra != rb and not (la.split()[0] in ("marker", "sweeptime", "trace", "scan") and numbers_close(ra, rb, 6)):
                diff += [la, "    - " + ra.replace("\n", "\n      "), "    + " + rb.replace("\n", "\n      ")]
        return diff, len(a)
    if part == "screens":
        for name in sorted(set(a) | set(b)):
            fa, fb = da / "screens" / name, db / "screens" / name
            if not (fa.exists() and fb.exists()):
                diff.append(name + ": only in one run")
                continue
            pa, pb = np.asarray(Image.open(fa)).copy(), np.asarray(Image.open(fb)).copy()
            changed = (pa != pb).any(axis=2)
            h, w = changed.shape
            if w == 320:
                changed[:, -1] = False          # bad LCD memory in the last column of the basic on the bench
                changed[210:232, :30] = False   # battery voltage
                changed[140:165, :30] = False   # firmware version
                if name == "high input.png":
                    changed[:, 30:] = False     # trace and marker
            else:
                changed[180:240, :30] = False   # firmware version, date and time
                changed[298:310, :30] = False   # battery voltage
                if name.startswith("generator"):
                    changed[256:, :30] = False  # the SD card and battery icons are not always drawn yet
                if name == "menu date time.png":
                    changed[:32] = False
            if name == "version.png":           # version, build date, stack addresses and time
                changed[:] = False
            if name.startswith("menu ") and (pa[h // 4, 5:w - 85].min(axis=1) > 180).mean() < 0.5:
                changed[:, :w - 80] = False     # a menu over the trace: only the buttons
                changed[h - 16:] = False        # below the last button
            if changed.any():
                ys, xs = np.nonzero(changed)
                diff.append("%s: %d pixels, x %d-%d, y %d-%d" % (name[:-4], changed.sum(), xs.min(), xs.max(), ys.min(),
                                                                 ys.max()))
        return diff, len(a)
    if part == "selftest":
        return ["test %s: %s -> %s" % (k, a.get(k), b.get(k)) for k in sorted(set(a) | set(b), key=int)
                if a.get(k) != b.get(k) or b.get(k) != "pass"], len(a)
    if part == "restart":
        a, b = ([[normal(y) for y in x] for x in run] for run in (a, b))
        return ["run %s: %s, expected %s" % (d, x, a[0]) for d, run in (("1", a), ("2", b)) for x in run
                if x != a[0]], len(a) + len(b)
    if part in ("sd", "checks"):
        return ["%s: %s -> %s" % (k, a.get(k), b.get(k)) for k in sorted(set(a) | set(b))
                if a.get(k) != b.get(k) or b.get(k) in (False, None)], len(a)
    if part == "cal":
        if not b["completes"]:
            diff.append("the LEVEL CAL fails: look at cal.png")
        for x, y in zip(a["after"], b["after"]):
            if x != y and not (x.split()[0] == y.split()[0] and x.split()[0] not in ("stored",)
                               and numbers_close(x, y, 0.01 if "GHz" in x else 0.5)):
                diff.append("%s -> %s" % (x, y))
        return diff, len(a["after"])
    for k in a:                                 # level, speed
        x, y = a[k], b.get(k, float("nan"))
        if part == "speed":
            bad = abs(y / x - 1) > 0.05
        elif "width" in k:
            bad = abs(y / x - 1) > 0.12
        else:                                   # the basic repeats less well, its RSSI has steps of 0.5 dB
            bad = abs(y - x) > (1.5 if "noise" in k or x < -80 else 0.7 if "lna off harmonic 1" in a else 1.2)
        if bad or y != y:
            diff.append("%s: %.2f -> %.2f" % (k, x, y))
    return diff, len(a)


def compare(da, db, parts):
    da, db = Path(da), Path(db)
    ia, ib = (json.loads((d / "info.json").read_text(encoding="utf-8")) for d in (da, db))
    print("%s -> %s, %s" % (ia["version"], ib["version"], ib["hw"]))
    if ia["id"] != ib["id"]:
        print("NOT THE SAME UNIT")
    total = 0
    for part in parts or Run.PARTS[1:] + ("cal",):
        fa, fb = da / (part + ".json"), db / (part + ".json")
        if not (fa.exists() and fb.exists()):
            continue
        diff, n = compare_part(part, da, db, *(json.loads(f.read_text(encoding="utf-8")) for f in (fa, fb)))
        heads = [x for x in diff if not x.startswith("  ")]
        total += len(heads)
        print("\n== %s: %d compared, %d different" % (part, n, len(heads)))
        print("\n".join(diff))
    return total


if __name__ == "__main__":
    if len(sys.argv) >= 4 and sys.argv[1] == "run":
        r = Run(sys.argv[2], sys.argv[3])
        try:
            r.run(sys.argv[4:])
        finally:
            r.end()
        sys.exit(1 if r.changed else 0)
    elif len(sys.argv) >= 4 and sys.argv[1] == "compare":
        sys.exit(1 if compare(sys.argv[2], sys.argv[3], sys.argv[4:]) else 0)
    else:
        print(__doc__)
        sys.exit(2)
