"""Reads the text of a tinySA screen: the results of MEASURE are only on the screen. The glyphs come from the fonts in the
firmware source.

  python screentext.py picture.png ...
"""
import re
import sys
from pathlib import Path

import numpy as np


def font(name, array, height):
    """The glyphs of a font as bits, the ones with the most pixels first."""
    src = (Path(__file__).resolve().parent.parent / name).read_text(encoding="latin-1")
    src = src[src.index(array + "[] ="):]
    src = re.sub(r"#if 0.*?#endif", "", src, count=1, flags=re.S)
    rows = re.findall(r"0b([01]{8})", src[:src.index("};")])
    widths = re.findall(r"0b[01]{8}(?:\|CW_0(\d))?", src[:src.index("};")])
    glyphs = []
    for n in range(len(rows) // height):
        g = rows[n * height:(n + 1) * height]
        bits = np.array([[c == "1" for c in r[:int(widths[n * height] or 8)]] for r in g])
        ch = chr(0x16 + n)
        if " " < ch < "\x7f" and bits.any():
            glyphs.append((ch, bits))
    return sorted(glyphs, key=lambda g: -g[1].sum())


FONTS = [font("Font7x13b.c", "x7x11b_bits", 11), font("Font5x7.c", "x5x7_bits", 7)]


def line(ink, y, glyphs):
    """The text with its top at row y of the boolean picture."""
    row = ink[y:y + len(glyphs[0][1])]
    width = row.shape[1]
    hits = {}                                   # per column the glyph with the most pixels
    for ch, bits in glyphs:
        w = bits.shape[1]
        ok = np.ones(width - w + 1, bool)
        for i in range(w):
            ok &= (row[:, i:width - w + 1 + i] == bits[:, i:i + 1]).all(axis=0)
        for x in np.nonzero(ok)[0]:
            hits.setdefault(int(x), (ch, w))
    text, x, end = "", 0, 0
    while x < width:
        if x in hits:
            ch, w = hits[x]
            text += (" " if text and x - end >= 4 else "") + ch
            x = end = x + w
        else:
            x += 1
    return text


def read(px, top=0, bottom=40):
    """The lines of text between two rows of a picture, in any colour."""
    ink = px[top:bottom].max(axis=2) > 150
    found = []
    for glyphs in FONTS:
        h = len(glyphs[0][1])
        for y in range(len(ink) - h + 1):
            t = line(ink, y, glyphs)
            found.append((len(re.sub(r"[^\w]", "", t)) * h, y, h, t))
    res = []
    while found:
        n, y, h, t = max(found)
        if n < 4 * h:
            break
        res.append((-h, y, t))
        found = [f for f in found if f[2] != h or f[1] >= y + h or f[1] + h <= y]
    return [t for _, _, t in sorted(res)]


def values(lines):
    """The results of the MEASURE functions in these lines: {name: value}, in Hz, dB, dBm or %."""
    text = " ".join(lines).replace("O", "0")    # these two look the same
    res = {}
    for name, value, unit in re.findall(r"(TINYSA NF ERR0R|TINYSA NF|GAIN|NF|SNR|DEPTH|DEVIATI0N|WIDTH|THD|0IP3): *"
                                        r"(-?[\d.]+) ?([kM]?)", text):
        name = name.replace("ERR0R", "ERROR").replace("DEVIATI0N", "DEVIATION").replace("0IP3", "OIP3")
        if name in res:
            name += " right"                    # OIP3: from the left and from the right line
        res[name] = float(value) * {"": 1, "k": 1e3, "M": 1e6}[unit]
    power = re.findall(r"(-?[\d.]+)dBm/", text)
    if len(power) == 3:
        res["POWER"] = float(power[1])
    return res


if __name__ == "__main__":
    from PIL import Image
    for name in sys.argv[1:]:
        text = read(np.asarray(Image.open(name).convert("RGB")))
        print(Path(name).stem, values(text), text)
