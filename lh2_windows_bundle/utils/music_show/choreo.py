"""Song analysis -> safe trajectories for 1 or 2 drones. No LLM: rules + a library of figures + a seed.

The drones are never planned one by one. The show is a few parameters that move in time:
    A = (c + a cos th, b sin th, z + d)      B = (c - a cos th, -b sin th, z - d)
so with a and b >= 0.75 the two are >= 1.5 m apart whatever the figure and the transition (at take-off and
landing a = 0.5, th = pi: exactly the two take-off points, 1 m apart). Each phrase of the music is a figure =
targets for the parameters + a whole number of quarter turns, so the drones line up at the end of the
phrase. Straight lines between targets are smoothed with a window, then a filter slows / shrinks only the
phrases that break a limit, until the whole show is inside.

Show axes (Live orientation 0): +X toward BS10, +Y left, +Z up; origin = take-off point of drone A.
"""
import math, os, random, re
import numpy as np

XMAX, YMAX, ZMIN, ZMAX = 4.0, 0.9, 1.0, 3.0          # room, as in the flown shows
V_XY, V_Z, A_MAX = 0.60, 0.35, 0.60                  # m/s, m/s, m/s^2
SEP_MIN, SEP_FLIGHT = 1.0, 1.4                       # horizontal distance of the two drones
HOME = {"A": (0.0, 0.0), "B": (1.0, 0.0)}
STAGGER = 3.0                                        # B takes off / lands 3 s after A
A_WORLD_X = -1.08                                    # where drone A takes off in the lighthouse frame
MAX_ANGLE, MAX_RANGE, MIN_STATIONS, DRONE_R = 69.0, 6.0, 2, 0.30
CLIMB, DESCENT = 8.0, 4.0                            # vertical 0 -> 1 m and 1 -> 0 m
DT = 0.05
MARGIN = 0.97                                        # the filter aims a little below the limits
_HERE = os.path.dirname(os.path.abspath(__file__))
# the firmware header in the repository, or its copy in the Windows bundle / desktop app
POSES = next((p for p in (os.path.join(_HERE, "../../rp2350_firmware/src/bs_poses_cal.h"), os.path.join(_HERE, "../../firmware/bs_poses_cal.h"))
              if os.path.exists(p)), os.path.join(_HERE, "../../rp2350_firmware/src/bs_poses_cal.h"))


def stations(path=POSES, a_world=(A_WORLD_X, 0.0)):
    """Calibrated base stations from the firmware header, in show coordinates."""
    num = r"\s*(-?[\d.]+(?:e-?\d+)?)f?\s*"
    txt = re.sub(r"/\*.*?\*/|//[^\n]*", "", open(path).read(), flags=re.S)
    S = np.array([[float(v) for v in m] for m in re.findall(r"\.origin\s*=\s*\{" + num + "," + num + "," + num + r"\}", txt)])
    S = S[np.abs(S).sum(1) > 0]
    if len(S) < 2:
        raise SystemExit("fewer than 2 calibrated stations in " + path)
    return S - [a_world[0], a_world[1], 0]


# ---------------------------------------------------------------- figures
# f(R, e, two, z) -> dict: kn = [(fraction of the phrase, {parameter: value})], turn = speed wanted (0..1),
# bob = up-down on the bar (m), anti = the two drones bob in opposition, sway = swing along the circle (m)
def _wide(R, e, two):
    return R.uniform(1.0, 1.5) + 1.1 * e

def orbita(R, e, two, z):
    return dict(kn=[(1, dict(a=R.uniform(.85, 1.2), b=.82, c=R.uniform(-2.2, 2.2), z=z, d=0))], turn=1, bob=.05 + .06 * e, anti=False, sway=0)
def grande_giro(R, e, two, z):
    return dict(kn=[(1, dict(a=_wide(R, e, two), b=.82, c=R.uniform(-1.2, 1.2), z=z, d=0))], turn=1, bob=.04 + .05 * e, anti=True, sway=0)
def spirale(R, e, two, z):
    return dict(kn=[(.5, dict(a=.8, b=.78, c=0, z=z - .25, d=0)), (1, dict(a=_wide(R, e, two), b=.82, c=0, z=z + .2, d=0))], turn=1, bob=0, anti=False, sway=0)
def elica(R, e, two, z):
    s = R.choice([-1, 1]) * (.2 + .25 * e)
    return dict(kn=[(.5, dict(a=.95, b=.82, c=R.uniform(-1.8, 1.8), z=z, d=s)), (1, dict(a=.95, b=.82, c=0, z=z, d=-s))], turn=1, bob=0, anti=False, sway=0)
def respiro(R, e, two, z):
    w = _wide(R, e, two); c = R.uniform(-.3, .3)
    return dict(kn=[(.5, dict(a=w, b=.82, c=c, z=z + .15, d=0)), (1, dict(a=.85, b=.78, c=c, z=z - .1, d=0))], turn=.35, bob=.05, anti=False, sway=0)
def altalena(R, e, two, z):
    return dict(kn=[(1, dict(a=R.uniform(.8, 1.3), b=.82, c=R.uniform(-2, 2), z=z, d=0))], turn=0, bob=.04, anti=True, sway=.12 + .12 * e)
def onda(R, e, two, z):
    return dict(kn=[(1, dict(a=R.uniform(1, 1.8), b=.82, c=R.uniform(-1.6, 1.6), z=z, d=0))], turn=.4, bob=.10 + .08 * e, anti=True, sway=0)
def deriva(R, e, two, z):
    s = R.choice([-1, 1]) * R.uniform(1.6, 2.8)
    return dict(kn=[(.5, dict(a=.9, b=.80, c=s, z=z, d=0)), (1, dict(a=.9, b=.80, c=-s * .3, z=z, d=0))], turn=.6, bob=.05, anti=False, sway=0)
def apice(R, e, two, z):
    return dict(kn=[(.55, dict(a=1.0, b=.82, c=0, z=2.88, d=0)), (1, dict(a=1.3, b=.82, c=0, z=2.88, d=0))], turn=1.1, bob=.08, anti=True, sway=0)
def otto(R, e, two, z):                                # one drone only: a figure of eight across the room
    return dict(kn=[(1, dict(a=_wide(R, e, two), b=.75, c=0, z=z, d=0, k8=1))], turn=.8, bob=.05, anti=False, sway=0)

#              (figure, best energy, how strongly)
LIBRARY = [(orbita, .55, 1), (grande_giro, .75, 1), (spirale, .7, 1.2), (elica, .65, 1), (respiro, .2, 1.3),
           (altalena, .3, 1.2), (onda, .45, 1), (deriva, .4, .8), (otto, .6, 1)]
NAMES = {f.__name__: f for f, *_ in LIBRARY}; NAMES["apice"] = apice
FIGURES = {   # for the page: what each figure does
    "orbita": "the two drones turn around a centre", "grande_giro": "a wide turn over the room",
    "spirale": "closes in, then opens out while climbing", "elica": "turning, one goes up while the other goes down",
    "respiro": "opens and closes on the phrase", "altalena": "swings back and forth on the bar",
    "onda": "up and down in turn on the bar", "deriva": "the pair slides along the room while turning",
    "otto": "figure of eight (one drone only)", "apice": "climax: at the top, wide and fast"}
DEFAULT_OPTS = dict(speed=1.0, size=1.0, height=0.0, overrides={})


def plan(an, n, seed, opts=None):
    """Phrases with their figure. Sections with the same letter get the same figures, mirrored."""
    two = n == 2; o = {**DEFAULT_OPTS, **(opts or {})}
    over = {int(k): v for k, v in (o["overrides"] or {}).items() if v in NAMES and not (two and v == "otto")}
    beats, bars = np.array(an["beats"]), np.array(an["beats"])[an["downbeat_index"]]
    D, secs = an["duration"], an["sections"]
    t0 = CLIMB + (STAGGER if two else 0) + 2.0             # both at 1 m
    down = STAGGER + DESCENT if two else DESCENT           # last seconds: vertical descent(s)
    t1 = D - down - 2.0 - 13.0                             # back over the take-off points from here on
    if t1 - t0 < 20:
        raise SystemExit("the song is too short for a show (at least 50 s)")
    per = float(np.median(np.diff(bars)))
    top = max((s["energy"], i) for i, s in enumerate(secs) if s["start"] < t1 - 12)[1]
    phrases, seen, last = [], {}, None
    for i, s in enumerate(secs):
        a, b = max(t0, s["start"]), min(t1, secs[i + 1]["start"] if i + 1 < len(secs) else D)
        if b - a < 4:
            if phrases and b > a:
                phrases[-1]["t1"] = b
            continue
        m = max(1, round((b - a) / 13)); cuts = [a]
        for k in range(1, m):                              # phrases start on a bar
            q = bars[np.abs(bars - (a + (b - a) * k / m)).argmin()]
            if q - cuts[-1] > 6 and b - q > 6:
                cuts.append(float(q))
        cuts.append(b)
        rep = seen.get(s["label"], 0); seen[s["label"]] = rep + 1
        e = s["energy"]; z = 1.45 + 1.1 * e
        for k, (p, q) in enumerate(zip(cuts[:-1], cuts[1:])):
            # its own random numbers for every phrase: changing one phrase leaves the others as they are;
            # same music (letter), same figures (a new set every two repetitions)
            R = random.Random(f"{seed}/{s['label']}/{rep // 2}/{k}")
            w = [(f, g * math.exp(-.5 * ((e - m_) / .22) ** 2) + .03) for f, m_, g in LIBRARY if f is not last and not (two and f is otto)]
            f = R.choices([v[0] for v in w], [v[1] for v in w])[0]
            if i == top and k == len(cuts) - 2:
                f = apice
            auto = f.__name__; last = f                 # the next phrase avoids the figure chosen automatically
            f = NAMES.get(over.get(len(phrases)), f)
            fig = f(R, e, two, float(np.clip(z + o["height"] + R.uniform(-.12, .12), 1.2, 2.85)))
            fig["bob"] *= min(o["speed"], 1.3); fig["sway"] *= o["speed"]
            for _, kn in fig["kn"]:
                lo = .75 if two else 0.0
                kn["a"] = lo + (kn["a"] - lo) * o["size"]; kn["c"] *= o["size"]
                if f is apice:
                    kn["z"] = min(2.88, kn["z"] + min(0, o["height"]))
            if not two:
                for _, kn in fig["kn"]:
                    kn["d"] = 0; kn.setdefault("k8", 0)
                    kn["a"] = min(2.6, kn["a"])
            for _, kn in fig["kn"]:
                kn.setdefault("k8", 0)
                if rep % 2:
                    kn["c"], kn["d"] = -kn["c"], -kn["d"]
                kn["c"] = float(np.clip(kn["c"], -(XMAX - .15 - kn["a"]), XMAX - .15 - kn["a"]))
            phrases.append(dict(t0=p, t1=q, section=i, label=s["label"], energy=e, figure=f.__name__, auto=auto, chosen=f.__name__ != auto,
                                dir=(1 if (i + k // 2) % 2 == 0 else -1), **fig))
    phrases[0]["t0"], phrases[-1]["t1"] = t0, t1
    for a, b in zip(phrases[:-1], phrases[1:]):
        a["t1"] = b["t0"]
    for p in phrases:
        T, R_ = p["t1"] - p["t0"], max((p["kn"][-1][1]["a"] + p["kn"][0][1]["a"]) / 2, .82)
        v = (.30 + .28 * p["energy"]) * p["turn"] * o["speed"]
        p["k"] = p["dir"] * int(round(v * T / (R_ * math.pi / 2))) if p["turn"] else 0
        if p["turn"] >= .8 and p["k"] == 0:
            p["k"] = p["dir"]
        p["home"] = None
    return phrases, dict(t0=t0, t1=t1, D=D, bar=per, n=n, down=down)


# ---------------------------------------------------------------- parameters -> positions
KEYS = ("a", "b", "c", "z", "d", "k8")

def _home(n):
    return dict(a=.5, b=.75, c=.5, z=1.0, d=0.0, k8=0.0) if n == 2 else dict(a=0.0, b=0.0, c=0.0, z=1.0, d=0.0, k8=0.0)

def _smooth(v, w):
    m = int(round(w / DT / 2)); h = np.hanning(2 * m + 3)[1:-1]; h /= h.sum()
    L = len(h) // 2
    return np.convolve(np.pad(v, L, mode="edge"), h, "valid")

def _bar_phase(an, t, bar):
    """Phase of the up-down movement: one cycle every 1, 2, 4 bars (at least 3.4 s), downbeats at the bottom."""
    bars = np.array(an["beats"])[an["downbeat_index"]]
    per = 1
    while per * bar < 3.4:
        per *= 2
    g = np.arange(len(bars)) / per
    ph = np.interp(t, bars, g, left=np.nan, right=np.nan)
    ph = np.where(t < bars[0], (t - bars[0]) / (per * bar), np.where(t > bars[-1], g[-1] + (t - bars[-1]) / (per * bar), ph))
    return 2 * math.pi * _smooth(ph, 4.0)

def _s7(u):
    u = np.clip(u, 0, 1); return u ** 4 * (35 - 84 * u + 70 * u ** 2 - 20 * u ** 3)

def _ramp(u, r=.25):
    """0 -> 1 at constant speed with soft ends (fraction r each): the take-off / landing profile."""
    u = np.clip(u, 0, 1); q = lambda v: (v - r / math.pi * np.sin(math.pi * v / r)) / 2   # area under a raised cosine
    return np.where(u < r, q(np.minimum(u, r)), np.where(u > 1 - r, 1 - r - q(np.minimum(1 - u, r)), u - r / 2)) / (1 - r)

def build(an, ph, info):
    """Sampled positions {drone: (N, 3)} every DT."""
    n, D = info["n"], info["D"]; two = n == 2
    t = np.arange(0, D + DT / 2, DT); W = 4.0; home = _home(n)
    kt, kv = [0, info["t0"] + W / 2], [home, home]
    tt, tv, th0 = [0, info["t0"] + W / 2], [0.0, 0.0], 0.0
    amp = {"bob": np.zeros_like(t), "sway": np.zeros_like(t), "anti": np.zeros_like(t)}
    for p in ph:
        a = kt[-1] if p is ph[0] else p["t0"]; T = p["t1"] - a
        for fr, kn in p["kn"]:
            kt.append(a + fr * T); kv.append(kn)
        th0 += p["k"] * math.pi / 2; tt.append(p["t1"]); tv.append(th0)
        on = (t >= p["t0"] + 1) & (t < p["t1"])
        amp["bob"][on] = p["bob"]; amp["sway"][on] = p["sway"]; amp["anti"][(t >= p["t0"]) & (t < p["t1"])] = p["anti"]
    t_home = D - info["down"] - W / 2 - .5
    kt += [t_home, D + 1]; kv += [home, home]; tt.append(D + 1); tv.append(th0)
    P = {k: _smooth(np.interp(t, kt, [float(v[k]) for v in kv]), W) for k in KEYS}
    phase = _bar_phase(an, t, info["bar"])
    bob, sway, anti = (_smooth(amp[k], W) for k in ("bob", "sway", "anti"))
    edge = np.clip(np.minimum((t - info["t0"]) / 4, (info["t1"] + 4 - t) / 4), 0, 1)
    bob, sway = bob * _s7(edge), sway * _s7(edge)
    th = math.pi * two + _smooth(np.interp(t, tt, tv), W) + sway / np.maximum(P["a"], .75) * np.sin(phase / 2)
    zb = -np.cos(phase)
    eight = P["k8"]
    x = P["a"] * np.cos(th); y = P["b"] * ((1 - eight) * np.sin(th) + eight * np.sin(2 * th))
    out = {}
    for i, name in enumerate("AB"[:n]):
        s = 1 - 2 * i
        z = P["z"] + s * P["d"] + bob * zb * (1 - 2 * anti * i)
        t_up = STAGGER * i; t_dn = D - info["down"] + STAGGER * i
        up, dn = _ramp((t - t_up) / CLIMB), _ramp((t - t_dn) / DESCENT)
        ground = np.minimum(up, 1 - dn)
        z = np.where(t < info["t0"], up, np.where(t > D - info["down"] - .01, ground, z))
        X = np.stack([P["c"] + s * x, s * y, z], 1)
        X[0] = [*HOME[name], 0]
        out[name] = X
    return t, out


# ---------------------------------------------------------------- limits
def visible(X, Y, st):
    """Usable stations for a drone at X (N, 3), the other at Y (or None)."""
    d = st[None] - X[:, None]; r = np.linalg.norm(d, axis=2)
    ok = (np.degrees(np.arccos(np.clip(d[..., 2] / r, -1, 1))) <= MAX_ANGLE) & (r <= MAX_RANGE)
    if Y is not None:
        w = (Y - X)[:, None]; u = np.clip((w * d).sum(2) / r ** 2, 0, 1)
        ok &= ~((np.linalg.norm(w - u[..., None] * d, axis=2) < DRONE_R) & (Y[:, 2:3] > .3))
    return ok.sum(1)

def measure(t, pos):
    M = {}
    for k, X in pos.items():
        v = np.gradient(X, t, axis=0); a = np.gradient(v, t, axis=0)
        M[k] = (np.hypot(v[:, 0], v[:, 1]), np.abs(v[:, 2]), np.linalg.norm(a, axis=1))
    return M

def fit(an, ph, info, st, log=None):
    """The safety filter: shrink / slow the phrases that break a limit. Returns None if it cannot."""
    starts = np.array([p["t0"] for p in ph])
    for it in range(220):
        t, pos = build(an, ph, info); M = measure(t, pos)
        hor, ver, vis = np.zeros(len(t), bool), np.zeros(len(t), bool), np.zeros(len(t), bool)
        for k, X in pos.items():
            vxy, vz, acc = M[k]
            hor |= (vxy > V_XY * MARGIN) | (acc > A_MAX * MARGIN) | (np.abs(X[:, 0]) > XMAX) | (np.abs(X[:, 1]) > YMAX)
            ver |= (vz > V_Z * MARGIN)
            fl = (t > info["t0"]) & (t < info["t1"])
            ver |= (X[:, 2] > ZMAX - .01) | (fl & (X[:, 2] < ZMIN))
            other = [pos[j] for j in pos if j != k]
            q = slice(None, None, 4)
            low = visible(X[q], other[0][q] if other else None, st) < MIN_STATIONS
            vis[q] |= low & (X[q, 2] > .3)
        bad = {}
        for name, mask in (("hor", hor), ("ver", ver), ("vis", vis)):
            for i in np.nonzero(mask)[0]:
                bad.setdefault(int(np.clip(np.searchsorted(starts, t[i], side="right") - 1, 0, len(ph) - 1)), set()).add(name)
        if not bad:
            tot = sum(p["k"] for p in ph) % 4 if info["n"] == 2 else 0
            if not tot:
                info["iterations"] = it
                return t, pos
            # the turns must bring each drone back over its own take-off point: take out a few quarters
            plus, minus = [p for p in ph if p["k"] > 0], [p for p in ph if p["k"] < 0]
            cp, cm = sum(p["k"] for p in plus), -sum(p["k"] for p in minus)
            use = plus if (tot <= 4 - tot and cp >= tot) or cm < 4 - tot else minus
            if not use:
                return None
            q = max(use, key=lambda p: abs(p["k"])); q["k"] -= 1 if q["k"] > 0 else -1
            continue
        home = _home(info["n"])
        for i, kinds in bad.items():
            p = ph[i]
            prev = ph[i - 1]["kn"][-1][1] if i else home
            nxt = ph[i + 1]["kn"][0][1] if i + 1 < len(ph) else home
            p["touched"] = p.get("touched", 0) + 1
            def blend(keys, g):
                for _, kn in p["kn"]:
                    for k in keys:
                        kn[k] += g * ((prev[k] + nxt[k]) / 2 - kn[k])
            if "hor" in kinds:
                p["sway"] *= .85; p["bob"] *= .93
                if abs(p["k"]) > 1 and p["touched"] % 3 == 0:
                    p["k"] -= 1 if p["k"] > 0 else -1
                else:
                    blend(("a", "c", "k8"), .12)
                if p["touched"] > 25 and p["k"]:
                    p["k"] -= 1 if p["k"] > 0 else -1; p["touched"] = 1
            if "ver" in kinds:
                p["bob"] *= .88; blend(("z", "d"), .10)
                for _, kn in p["kn"]:
                    top = ZMAX - .03 - p["bob"] - abs(kn["d"])
                    kn["z"] = min(kn["z"], top)
            if "vis" in kinds:
                for _, kn in p["kn"]:
                    kn["c"] *= .85; kn["d"] *= .7
                    kn["a"] = max(home["a"] if info["n"] == 1 else .78, kn["a"] * .93)
                    kn["z"] -= .03
    return None


def score(ph, t, pos):
    """How well the movement follows the music: speed against energy, speed at the climax, use of the room, variety."""
    v = np.mean([np.linalg.norm(np.gradient(X, t, axis=0), axis=1) for X in pos.values()], axis=0)
    m = np.array([v[(t >= p["t0"]) & (t < p["t1"])].mean() for p in ph]); e = np.array([p["energy"] for p in ph])
    corr = float(np.corrcoef(m, e)[0, 1]) if len(ph) > 2 and np.ptp(e) > 0 and np.ptp(m) > 0 else 0.0
    reach = max(float(np.abs(X[:, 0]).max()) for X in pos.values())
    return corr + float(m[e.argmax()]) + .15 * reach + .05 * len({p["figure"] for p in ph}), corr


def make(an, n, seed, st, candidates=12, opts=None, variant=None):
    """The best of `candidates` choreographies that pass the filter (each seed tries its own). With `variant`
    (a candidate found before) only that one is planned again: new options change that show, not another one."""
    best = None
    tries = [variant] if variant is not None else []
    for s in tries + list(range((seed - 1) * candidates, seed * candidates)):
        if best is not None and tries and s != variant:
            break
        ph, info = plan(an, n, s, opts)
        r = fit(an, ph, info, st)
        if r:
            q, corr = score(ph, *r)
            if best is None or q > best[0]:
                info["seed"], info["corr"], info["variant"] = seed, corr, s
                best = (q, (*r, ph, info))
    if best is None:
        raise SystemExit(f"no safe show found with --seed {seed}: try another one")
    return best[1]
