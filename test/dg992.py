"""A Rigol DG992 as signal source for pair.py: it takes the generator commands of a tinySA, and gives signals a tinySA
cannot make: two tones, and a carrier with harmonics at chosen levels. Only one channel is used, the other one is never
touched: the bench server (tinyMCP) shares the DG992 between the two. Needs pyvisa and pyvisa-py."""
import math

import pyvisa

RESOURCE = "TCPIP0::127.0.0.1::8472::SOCKET"     # the bench server
MAX_LEVEL = -20.                                # dBm, all tones together: the input of the tinySA


def vpp(dbm):
    """Peak-peak voltage of a sine in 50 ohm."""
    return 2 * math.sqrt(2 * 50 * 10 ** (dbm / 10) / 1000)


def total(levels):
    return 10 * math.log10(sum(10 ** (v / 10) for v in levels))


class Dg992:
    def __init__(self, channel=2):
        self.v = pyvisa.ResourceManager("@py").open_resource(RESOURCE, read_termination="\n", write_termination="\n",
                                                             timeout=5000)
        self.n = channel
        self.idn = self.v.query("*IDN?").strip()
        assert "DG992" in self.idn, self.idn
        self.reset()

    def write(self, *lines):
        """:S and :O stand for :SOURn and :OUTPn of the one channel."""
        for line in lines:
            assert line[:2] in (":S", ":O") and line[2] in " :", line
            self.v.write({"S": ":SOUR%d", "O": ":OUTP%d"}[line[1]] % self.n + line[2:])
            error = self.v.query(":SYST:ERR?").strip()      # after every line: it loses lines sent in one go
            assert error.startswith(("0", "+0")), "%s -> %s" % (line, error)

    def reset(self):
        """Output off, then a plain sine at a low level."""
        self.on, self.mod, self.f, self.level = False, "off", 10e6, -30.
        self.set = {"depth": 80, "freq": 1000, "deviation": 3000, "period": 0.005, "ontime": 0.001}
        self.write(":O OFF", ":O:LOAD 50", ":S:MOD OFF", ":S:BURS OFF", ":S:FUNC SIN",
                   ":S:VOLT:OFFS 0", ":S:VOLT:UNIT DBM")
        self.apply()

    def apply(self):
        assert self.level <= MAX_LEVEL and 1 <= self.f <= 100e6, (self.level, self.f)
        self.write(":S:VOLT %.2f" % self.level, ":S:FREQ %.3f" % self.f)

    def modulate(self, kind):
        self.write(":S:MOD OFF", ":S:BURS OFF")
        s = self.set
        if kind == "am":
            self.write(":S:MOD:TYP AM", ":S:AM:SOUR INT", ":S:AM:INT:FUNC SIN", ":S:AM:INT:FREQ %g" % s["freq"],
                       ":S:AM %g" % s["depth"], ":S:MOD ON")
        elif kind == "fm":
            self.write(":S:MOD:TYP FM", ":S:FM:SOUR INT", ":S:FM:INT:FUNC SIN", ":S:FM:INT:FREQ %g" % s["freq"],
                       ":S:FM %g" % s["deviation"], ":S:MOD ON")
        elif kind == "burst":
            self.write(":S:BURS ON", ":S:BURS:MODE TRIG",       # it takes the rest only when it is on
                       ":S:BURS:NCYC 1",                        # a longer burst from before limits the period
                       ":S:BURS:INT:PER %g" % s["period"], ":S:BURS:NCYC %d" % round(s["ontime"] * self.f))
            assert self.v.query(":SOUR%d:BURS:TRIG:SOUR?" % self.n).strip() == "INT"
            period = float(self.v.query(":SOUR%d:BURS:INT:PER?" % self.n))
            assert s["ontime"] >= s["period"] or abs(period / s["period"] - 1) < 0.001, period
        else:
            assert kind == "off", kind
        self.mod = kind

    def output(self, on):
        assert not on or self.mod != "am" or self.level >= -53, "no AM below -53 dBm: at -56 dBm the depth is about 5 %"
        self.write(":O ON" if on else ":O OFF")
        self.on = on

    def cmd(self, line, timeout=0):
        """A generator command of the tinySA."""
        w = line.split()
        if w[0] == "modulation":
            if w[1] in self.set:
                scale = {"m": 1e-3, "u": 1e-6}.get(w[2][-1], 1)
                self.set[w[1]] = float(w[2].rstrip("mu")) * scale
                if self.mod != "off":
                    self.modulate(self.mod)
            elif w[1] != "count":
                self.modulate(w[1])
        elif w[0] == "level":
            self.level = float(w[1])
            self.apply()
        elif w[:2] == ["sweep", "center"]:
            self.f = float(w[2].replace("M", "e6").replace("k", "e3"))
            self.apply()
        elif w[0] == "output":
            self.output(w[1] == "on")
        else:
            assert line in ("mode low output", "sweep span 0", "resume", "pause"), line
        return ""

    def cmds(self, *lines):
        for line in lines:
            self.cmd(line)

    def harmonics(self, f, levels):
        """A carrier at f and its harmonics: {order: dBm}, order 1 to 8. The output is off during the change."""
        assert total(levels.values()) <= MAX_LEVEL and f <= 25e6
        self.write(":O OFF", ":S:MOD OFF", ":S:BURS OFF", ":S:FUNC HARM", ":S:VOLT:UNIT DBM")
        self.f, self.level = f, levels[1]
        self.apply()
        self.write(":S:HARM:ORDE 8", ":S:HARM:TYP USER",
                   ":S:HARM:USER X" + "".join("01"[n in levels] for n in range(2, 9)))
        for n, v in levels.items():
            if n > 1:
                self.write(":S:HARM:AMPL %d,%.2f" % (n, v))
                assert abs(float(self.v.query(":SOUR%d:HARM:AMPL? %d" % (self.n, n))) - v) < 0.1
        if self.on:
            self.write(":O ON")

    def two_tones(self, f1, f2, level):
        """Two tones of the same level, up to 20 MHz. The output is off during the change."""
        assert total((level, level)) <= MAX_LEVEL and max(f1, f2) <= 20e6
        self.write(":O OFF", ":S:MOD OFF", ":S:BURS OFF", ":S:FUNC DUALTONE", ":S:VOLT:UNIT VPP",
                   ":S:VOLT %.5f" % (2 * vpp(level)), ":S:FUNC:DUALT:FREQ1 %.1f" % f1, ":S:FUNC:DUALT:FREQ2 %.1f" % f2)
        assert self.v.query(":SOUR%d:VOLT:UNIT?" % self.n).strip() == "VPP"
        if self.on:
            self.write(":O ON")

    def close(self):
        self.reset()
        self.v.close()


class Source:
    """The DG992 in the place of the second unit of pair.py."""
    ultra = False
    changed = False

    def __init__(self):
        self.u = Dg992()
        self.version = self.u.idn.split(",")[1]

    def defaults(self):
        self.u.reset()

    def end(self):
        self.u.close()
