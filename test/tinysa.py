"""Serial console of a tinySA, for the regression test."""
import re
import time

import numpy as np
import serial
from serial.tools import list_ports

PROMPT = b"ch> "


class Timeout(Exception):
    pass


class TinySA:
    width, height, menu_min = 480, 320, 9       # tinySA Ultra

    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.05)
        self.serial_number = next((p.serial_number for p in list_ports.comports() if p.device == port), "")
        self.raw("", quiet=2, timeout=45)                   # a command waiting for the unit holds the console up to 20 s
        for line in ("touch 160 100", "release 160 100",    # leaves a screen that waits for a touch, or opens the menu
                     "menu", "pause"):                      # closes the menu; DEBUG FREQ can be on from a run that was cut off
            self.raw(line, timeout=5)
        self.sync()

    def close(self):
        self.s.close()

    def sync(self):
        """Up to the prompt, whatever was going on."""
        self.s.reset_input_buffer()
        self.s.write(b"\r")
        self._read_prompt(10)

    def _read_prompt(self, timeout):
        """Everything up to a prompt that is followed by silence."""
        buf = b""
        end = time.time() + timeout
        while time.time() < end:
            new = self.s.read(65536)
            buf += new
            if not new and buf.endswith(PROMPT):
                return buf
        raise Timeout("no prompt within %.0f s, last: %r" % (timeout, buf[-80:]))

    def cmd(self, line, timeout=10):
        """Reply of a text command, without the echo and the prompt."""
        self.s.reset_input_buffer()
        self.s.write(line.encode() + b"\r")
        buf = self._read_prompt(timeout)[:-len(PROMPT)].decode("latin-1")
        buf = buf.replace("\r\n", "\n")
        if buf.startswith(line):
            buf = buf[len(line):]
        return buf.strip("\n")

    def raw(self, line, quiet=0.45, timeout=20):
        """Everything that comes until the unit is silent: the debug lines of a running sweep go through the prompt."""
        self.s.reset_input_buffer()
        self.s.write(line.encode() + b"\r")
        buf = b""
        end = time.time() + timeout
        last = time.time()
        while time.time() < end and time.time() - last < quiet:
            new = self.s.read(65536)
            if new:
                buf += new
                last = time.time()
        return buf.decode("latin-1").replace("\r\n", "\n")

    def cmds(self, *lines):
        for line in lines:
            self.cmd(line)

    def capture(self, timeout=10):
        """The screen as an array height x width x 3."""
        size = self.width * self.height * 2
        self.s.reset_input_buffer()
        self.s.write(b"capture\r")
        head = b"capture\r\n"
        buf = b""
        end = time.time() + timeout
        while len(buf) < len(head) + size + len(PROMPT):
            if time.time() > end:
                self.sync()
                raise Timeout("capture: %d of %d bytes" % (len(buf), len(head) + size))
            buf += self.s.read(65536)
        px = np.frombuffer(buf[len(head):len(head) + size], dtype=">u2").astype(np.uint16)
        rgb = np.stack([(px >> 11) << 3, ((px >> 5) & 63) << 2, (px & 31) << 3], axis=-1).astype(np.uint8)
        return rgb.reshape(self.height, self.width, 3)

    def touch(self, x, y, hold=0.25, after=0.45):
        """One touch, slow enough for the UI: a burst of touches can hang it."""
        self.cmd("touch %d %d" % (x, y))
        time.sleep(hold)
        self.cmd("release %d %d" % (x, y))
        time.sleep(after)

    def menu_item(self, item, count):
        """Touch button `item` (from 1) of an open menu with `count` buttons, BACK included."""
        n = min(max(count, self.menu_min), 16)
        h = self.height // n - 1
        self.touch(self.width - 40, int((item - 0.5) * h))

    def keypad_back(self):
        """The <- key: leaves a keypad with nothing entered."""
        self.touch(int(self.width * 0.625), int((self.height - 32) * 0.875))

    def version(self):
        m = re.search(r"v[0-9.]+-\d+-g[0-9a-f]+\S*", self.cmd("version"))
        return m.group(0) if m else "unknown"
