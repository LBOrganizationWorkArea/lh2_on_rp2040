"""Song analysis -> LED colours of each drone, and the Skybrush light program.

Every chord has its own colour in the palette (the same chord always looks the same); brightness follows
the music; every beat is a pulse as strong as the beat; strong hits are a short flash. Each section has a
way for the two drones to share the beats: together, in turn, or in two colours.
"""
import base64
from collections import Counter

STYLES = {     # four chord colours, flash
    "notte":    ([(25, 40, 255), (130, 0, 255), (0, 150, 220), (255, 90, 10)], (200, 220, 255)),
    "tramonto": ([(255, 80, 0), (255, 20, 60), (255, 170, 20), (170, 0, 200)], (255, 225, 170)),
    "festa":    ([(255, 0, 30), (0, 220, 40), (0, 80, 255), (255, 190, 0)], (255, 255, 255)),
    "ghiaccio": ([(0, 120, 255), (0, 230, 200), (110, 120, 255), (210, 230, 255)], (255, 255, 255)),
}
FLASH_GAP = 1.0          # s between flashes; with one pulse per beat at most, always under 3 per second
FLOOR = 0.22             # the LED never goes darker than this in flight: the drone must stay visible


def auto_style(an):
    if an["minor_share"] > .45:
        return "notte"
    return "festa" if an["bpm"] > 112 and sum(an["accent_per_beat"]) / len(an["accent_per_beat"]) > .5 else "tramonto"


def _mul(c, g):
    return tuple(int(min(255, v * g)) for v in c)


def events(an, info, style):
    """{drone: [(t0, t1, 'set' | 'fade', rgb)]} without gaps or overlaps from 0 to the landing."""
    pal, white = STYLES[style]
    order = [c for c, _ in Counter(an["chords"]).most_common()]
    col = {c: i % len(pal) for i, c in enumerate(order)}
    beats, ch, E, acc = an["beats"], an["chords"], an["energy_per_beat"], an["accent_per_beat"]
    bar_of, ib = {}, -1
    downs = set(an["downbeat_index"])
    step = 2 if an["bpm"] > 170 else 1                      # never more than ~3 pulses per second
    modes, seen = [], {}
    for s in an["sections"]:
        modes.append("respiro" if s["energy"] < .3 else seen.setdefault(s["label"], ("turni", "insieme", "due_colori")[len(seen) % 3]))
    hits, last = [], -9
    for h in an["hits"]:
        if h - last >= FLASH_GAP:
            hits.append(h); last = h
    out = {}
    for n, name in enumerate("AB"[:info["n"]]):
        ev, sec, land = [], 0, info["D"] - info["down"] + n * 3.0
        end = land + 4.0
        first = beats[0] if beats[0] > .02 else 0.0
        if first:
            ev.append((0.0, first, "fade", _mul(pal[0], FLOOR)))
        prev = pal[0]; count = -1
        for i in range(0, len(beats) - 1, step):
            t0, t1 = beats[i], beats[min(i + step, len(beats) - 1)]
            if t0 >= land - 1:
                break
            while sec + 1 < len(an["sections"]) and t0 >= an["sections"][sec + 1]["start"] - .05:
                sec += 1
            count = 0 if i in downs else count + 1
            mode = modes[sec] if info["n"] == 2 or modes[sec] == "respiro" else "insieme"
            c = pal[(col[ch[i]] + (n if mode == "due_colori" else 0)) % len(pal)]
            hi = .45 + .55 * E[i]
            if mode == "respiro":                           # calm: no pulses, a slow breath over the bar
                up = (count // 2) % 2 == n % 2
                ev.append((t0, t1, "fade", _mul(c, hi if up else max(FLOOR, hi * .45))))
            else:
                mine = mode != "turni" or count % 2 == n
                low = max(FLOOR, hi * .38)
                if mine:
                    top = min(1.0, hi * (.75 + .35 * acc[i]))
                    flash = any(abs(h - t0) < .12 for h in hits)
                    d = min(.12 if flash else .08, (t1 - t0) / 3)
                    ev += [(t0, t0 + d, "set", white if flash else _mul(c, top)), (t0 + d, t1, "fade", _mul(c, low))]
                else:
                    ev.append((t0, t1, "fade", _mul(c, low)))
            prev = c
        ev.append((ev[-1][1], land, "fade", _mul(prev, .5)))
        ev += [(land, end - .3, "fade", (255, 190, 120)), (end - .3, end, "fade", (0, 0, 0))]
        out[name] = [e for e in ev if e[1] > e[0]]
    return out


def program(ev):
    """Skybrush light bytecode (base64): 0x02 wait, 0x04 set colour, 0x08 fade to colour; 20 ms ticks."""
    def varint(n):
        b = bytearray()
        while True:
            b.append((n & 0x7F) | (0x80 if n > 0x7F else 0)); n >>= 7
            if not n:
                return b
    code, now = bytearray([0x04, 0, 0, 0, 0]), 0
    for t0, t1, how, rgb in ev:
        a, b = round(t0 / .02), round(t1 / .02)
        if a > now:
            code += bytes([0x02]) + varint(a - now); now = a
        if b > now:
            code += bytes([0x04 if how == "set" else 0x08, *rgb]) + varint(b - now); now = b
    return base64.b64encode(bytes(code + b"\x00")).decode()
