"""Song -> drone show (movement + lights) for Skybrush, offline and without LLMs.

    python make_show.py "song.mp3" --drones 2 --out FOLDER [--seed 1] [--style notte] [--analysis edited.json]

Writes the .skyc for Skybrush Live, a copy with the audio inside for the preview, the music as WAV with
play_at.py to start it with the show, a picture, and the analysis (edit it and give it back to correct
beats / sections). Change --seed for another choreography of the same song. At most 8 minutes.
"""
import argparse, io, json, math, os, re, shutil, sys, warnings, zipfile
import numpy as np
from scipy.interpolate import CubicSpline
warnings.filterwarnings("ignore", message=".*longdouble.*")
try:
    from . import analyze, choreo, lights
except ImportError:                                      # run as a script
    import analyze, choreo, lights

MAX_S = 480.0
MAX_BYTES = 40000        # per drone: the flight controller keeps the whole show file in RAM (block limit 64 KB)


def bezier(t, X, step, t_end):
    S, V = CubicSpline(t, X), CubicSpline(t, X).derivative()
    nodes = np.append(np.arange(0, t_end - step * .3, step), t_end)
    p, v = S(nodes), V(nodes); v[0] = v[-1] = 0
    r = lambda q: [round(float(c), 4) + 0.0 for c in q]
    pts = [[0.0, r(p[0]), []]]
    for i in range(1, len(nodes)):
        d = nodes[i] - nodes[i - 1]
        still = np.abs(p[i] - p[i - 1]).max() < 1e-4 and np.abs(v[i - 1:i + 1]).max() < 1e-3
        pts.append([round(float(nodes[i]), 4), r(p[i]), [] if still else [r(p[i - 1] + v[i - 1] * d / 3), r(p[i] - v[i] * d / 3)]])
    return pts


def sample(pts, ts):
    """Position, velocity, acceleration of exported points (what the drone will really fly)."""
    T = np.array([q[0] for q in pts]); i = np.clip(np.searchsorted(T, ts, side="right") - 1, 0, len(pts) - 2)
    P0 = np.array([q[1] for q in pts[:-1]]); P3 = np.array([q[1] for q in pts[1:]])
    C = np.array([q[2] if q[2] else [a[1], q[1]] for a, q in zip(pts[:-1], pts[1:])])
    d = np.diff(T)[i][:, None]; u = np.clip((ts - T[i])[:, None] / d, 0, 1); w = 1 - u
    a, b, c, e = P0[i], C[i, 0], C[i, 1], P3[i]
    X = w ** 3 * a + 3 * w * w * u * b + 3 * w * u * u * c + u ** 3 * e
    V = 3 * (w * w * (b - a) + 2 * w * u * (c - b) + u * u * (e - c)) / d
    A = 6 * (w * (c - 2 * b + a) + u * (e - 2 * c + b)) / d ** 2
    out = ts > T[-1]; V[out] = 0; A[out] = 0
    return X, V, A


def verify(skyc, st):   # path or file object
    """Independent check on the finished file: reads it back and measures every rule."""
    with zipfile.ZipFile(skyc) as z:
        show = json.loads(z.read("show.json")); tr = []
        for d in show["swarm"]["drones"]:
            tr.append(json.loads(z.read(d["settings"]["trajectory"]["$ref"][2:-1])))
    n = len(tr); D = max(q["landingTime"] for q in tr); ts = np.arange(0, D, .02)
    smp = [sample(q["points"], ts) for q in tr]; rep, bad = {"durata_s": round(D, 1)}, []
    def rule(name, value, ok):
        rep[name] = value
        if not ok:
            bad.append(name)
    for i, (X, V, A) in enumerate(smp):
        N, q = "AB"[i], tr[i]
        fl = (ts > q["takeoffTime"] + choreo.CLIMB) & (ts < q["landingTime"] - choreo.DESCENT)
        vxy, vz, acc = np.hypot(V[:, 0], V[:, 1]).max(), np.abs(V[:, 2]).max(), np.linalg.norm(A, axis=1).max()
        rule(f"{N} vel orizz max", round(float(vxy), 3), vxy <= choreo.V_XY + 1e-3)
        rule(f"{N} vel vert max", round(float(vz), 3), vz <= choreo.V_Z + 1e-3)
        rule(f"{N} acc max", round(float(acc), 3), acc <= choreo.A_MAX + 1e-3)
        rule(f"{N} x", [round(float(X[:, 0].min()), 2), round(float(X[:, 0].max()), 2)], np.abs(X[:, 0]).max() <= choreo.XMAX)
        rule(f"{N} y", [round(float(X[:, 1].min()), 2), round(float(X[:, 1].max()), 2)], np.abs(X[:, 1]).max() <= choreo.YMAX)
        zr = X[fl, 2].min(), X[fl, 2].max()
        rule(f"{N} quota", [round(float(zr[0]), 2), round(float(zr[1]), 2)], zr[0] >= choreo.ZMIN - .02 and zr[1] <= choreo.ZMAX)
        ends = np.abs(X[0, :2] - choreo.HOME[N]).max(), np.abs(X[-1, :2] - choreo.HOME[N]).max(), abs(X[-1, 2])
        rule(f"{N} atterra a (errore m)", round(float(max(ends)), 3), max(ends) < .01)
        s = slice(None, None, 5); air = X[s, 2] > .3
        vis = choreo.visible(X[s], smp[1 - i][0][s] if n == 2 else None, st)[air]
        rule(f"{N} stazioni min", int(vis.min()), vis.min() >= choreo.MIN_STATIONS)
        rep[f"{N} secondi con solo 2 stazioni"] = round(float((vis == 2).sum() * .1), 1)
    if n == 2:
        d = np.hypot(*(smp[0][0] - smp[1][0])[:, :2].T); fl = (ts > 25) & (ts < D - 21)
        rule("distanza orizz min", round(float(d.min()), 3), d.min() >= choreo.SEP_MIN - 2e-3)
        rule("distanza orizz min in volo", round(float(d[fl].min()), 3), d[fl].min() >= choreo.SEP_FLIGHT)
        rule("B parte/atterra dopo A (s)", tr[1]["takeoffTime"] - tr[0]["takeoffTime"], tr[1]["landingTime"] - tr[0]["landingTime"] >= 2.99)
    return rep, bad


def write_skyc(out, title, an, trajs, prog, info, audio=None):
    files, drones = {}, []
    for i, k in enumerate(trajs):
        nm = f"Drone {i + 1}"; home = [*choreo.HOME[k], 0.0]
        files[f"drones/{nm}/trajectory.json"] = json.dumps({"version": 1, "takeoffTime": i * choreo.STAGGER, "landingTime": trajs[k][-1][0], "points": trajs[k]})
        files[f"drones/{nm}/lights.json"] = json.dumps({"version": 1, "data": prog[k]})
        drones.append({"type": "generic", "settings": {"trajectory": {"$ref": f"./drones/{nm}/trajectory.json#"},
                       "lights": {"$ref": f"./drones/{nm}/lights.json#"}, "home": home, "landAt": home, "name": nm}})
    show = {"version": 1, "settings": {"cues": {"$ref": "./cues.json"}, "validation": {
                "maxAccelerationXY": 1.0, "maxAccelerationZ": 1.0, "maxAltitude": 3.2, "maxVelocityXY": 1.0, "maxVelocityZ": 1.0,
                "maxYawRate": 30.0, "minDistance": 1.0, "minNavAltitude": 1.0}},
            "swarm": {"drones": drones}, "environment": {"type": "outdoor"}, "meta": {"title": title},
            "media": {"audio": {"data": {"$ref": "./media/musica.wav"}, "mediaType": "audio/wav", "startTime": 0}} if audio else {}}
    cues = {"version": 1, "items": [{"time": s["start"], "name": f"{s['label']} {i + 1}"} for i, s in enumerate(an["sections"])]}
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("show.json", json.dumps(show, indent=2)); z.writestr("cues.json", json.dumps(cues, indent=2))
        for p, d in files.items():
            z.writestr(p, d)
        if audio:
            z.writestr("media/musica.wav", audio)


def fc_bytes(pts, prog):
    """Approximate size of the show file on the flight controller."""
    n = 0
    for a, b in zip(pts[:-1], pts[1:]):
        q = np.round(np.array([a[1], *(b[2] or []), b[1]]), 3)
        n += 3 + sum(0 if np.ptp(q[:, j]) == 0 else 2 * (len(q) - 1) for j in range(3))
    return n + len(prog) * 3 // 4 + 60


def plot(path, title, an, t, pos, ev, ph, info, x):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig = plt.figure(figsize=(17, 11)); g = fig.add_gridspec(5, 3, width_ratios=[1, 1.4, 1.4], hspace=.45)
    top = fig.add_subplot(g[:, 0]); ax = [fig.add_subplot(g[i, 1:]) for i in range(5)]
    k = len(x) // 3000; env = np.abs(x[:k * 3000]).reshape(3000, k).max(1)
    tx = np.arange(3000) * k / analyze.SR; m = tx < info["D"]
    ax[0].fill_between(tx[m], -env[m], env[m], color="0.6", lw=0); ax[0].set_title(f"{title}: musica, sezioni (lettera uguale = musica simile) ed energia", fontsize=10)
    for i, s in enumerate(an["sections"]):
        e = an["sections"][i + 1]["start"] if i + 1 < len(an["sections"]) else info["D"]
        ax[0].axvspan(s["start"], e, color=plt.cm.YlOrRd(.1 + .7 * s["energy"]), alpha=.5, lw=0); ax[0].text(s["start"] + 1, env.max() * .75, s["label"], weight="bold")
    ax[0].set_yticks([])
    for n, (name, X) in enumerate(pos.items()):
        col = np.zeros((len(t), 3)); cur = np.zeros(3)
        for a, b, how, rgb in ev[name]:
            i = (t >= a) & (t < b); c = np.array(rgb) / 255; u = np.clip((t[i] - a) / (b - a), 0, 1)[:, None]
            col[i] = c if how == "set" else cur + (c - cur) * u; cur = c
        vis = np.clip(col ** .7, 0, 1)
        top.scatter(-X[:, 1], X[:, 0], c=vis, s=3); top.plot(-choreo.HOME[name][1], choreo.HOME[name][0], "k^" if n == 0 else "ks", ms=9)
        ax[1].imshow(vis[None], extent=[0, t[-1], -n - .9, -n], aspect="auto", interpolation="nearest"); ax[1].text(-3, -n - .6, name, ha="right")
        ax[2].plot(t, X[:, 2], label=name, color=f"C{n}"); ax[3].plot(t, X[:, 0], label=f"{name} x", color=f"C{n}"); ax[3].plot(t, X[:, 1], ":", label=f"{name} y", color=f"C{n}")
        v, vz, _ = choreo.measure(t, {name: X})[name]
        ax[4].plot(t, v, color=f"C{n}", label=f"{name} orizz."); ax[4].plot(t, vz, "--", color=f"C{n}", label=f"{name} vert.", lw=.8)
    ax[1].set_ylim(-len(pos), 0); ax[1].set_yticks([]); ax[1].set_title("Luci", fontsize=10)
    ax[2].axhline(choreo.ZMAX, color="k", ls=":", lw=.8); ax[2].set_ylim(0, 3.6); ax[2].set_title("Quota [m] e figure", fontsize=10)
    for p in ph:
        ax[2].axvline(p["t0"], color="0.8", lw=.6); ax[2].text(p["t0"] + .5, 3.15 + .2 * (ph.index(p) % 2), p["figure"], fontsize=7)
    ax[3].set_title("Posizione [m] (x verso BS10, y a sinistra)", fontsize=10)
    ax[4].axhline(choreo.V_XY, color="k", ls=":", lw=.8); ax[4].set_title("Velocità [m/s]", fontsize=10); ax[4].set_xlabel("tempo [s]")
    for a in ax[2:]:
        a.legend(fontsize=7, loc="lower right", ncol=4)
    for a in ax:
        a.set_xlim(0, info["D"])
    top.add_patch(plt.Rectangle((-choreo.YMAX, -choreo.XMAX), 2 * choreo.YMAX, 2 * choreo.XMAX, fill=False, ls="--", color="gray"))
    top.set_aspect("equal"); top.set_title("Dall'alto", fontsize=10); top.set_ylabel("x verso BS10 [m]"); top.set_facecolor("0.93")
    fig.savefig(path, dpi=95, bbox_inches="tight")


def generate(an, drones, seed, style, st, opts=None, variant=None):
    """Analysis -> finished show: trajectories, lights, checked .skyc (bytes). Used by the CLI and by LightHouse Studio."""
    t, pos, ph, info = choreo.make(an, drones, seed, st, opts=opts, variant=variant)
    ev = lights.events(an, info, style); prog = {k: lights.program(e) for k, e in ev.items()}
    for step in (1.0, .8, .6, .5, .4, .3, .2):              # the longest pieces that still fly the same curve
        tr = {k: bezier(t, X, step, info["D"] - info["down"] + choreo.STAGGER * i + choreo.DESCENT) for i, (k, X) in enumerate(pos.items())}
        err = max(np.abs(sample(tr[k], t)[0] - pos[k])[t < tr[k][-1][0]].max() for k in pos)
        buf = io.BytesIO(); write_skyc(buf, an["title"], an, tr, prog, info); rep, bad = verify(buf, st)
        if err < .005 and not bad:
            break
    size = {k: fc_bytes(tr[k], prog[k]) for k in tr}
    if max(size.values()) > MAX_BYTES:
        bad.append("file troppo grande per il flight controller")
    return dict(t=t, pos=pos, phrases=ph, info=info, events=ev, program=prog, traj=tr, report=rep, bad=bad,
                size=size, step=step, err=err, skyc=buf.getvalue())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("song"); ap.add_argument("--out", required=True); ap.add_argument("--drones", type=int, choices=(1, 2), default=2)
    ap.add_argument("--seed", type=int, default=1); ap.add_argument("--style", choices=["auto", *lights.STYLES], default="auto")
    ap.add_argument("--analysis"); ap.add_argument("--bpm", type=float); ap.add_argument("--meter", type=int, choices=(3, 4))
    ap.add_argument("--max-seconds", type=float, default=MAX_S); ap.add_argument("--ffmpeg"); ap.add_argument("--click", action="store_true", help="also write the song with a click on every beat, to check them by ear")
    ap.add_argument("--poses", default=choreo.POSES)
    a = ap.parse_args()
    title = re.sub(r"\s*\([^)]*remaster[^)]*\)", "", os.path.splitext(os.path.basename(a.song))[0], flags=re.I).strip()
    slug = re.sub(r"[^a-z0-9]+", "_", title.lower()).strip("_") or "show"
    os.makedirs(a.out, exist_ok=True); base = os.path.join(a.out, f"{slug}_{a.drones}d")
    x = analyze.decode(a.song, a.ffmpeg)
    if a.analysis:
        an = json.load(open(a.analysis, encoding="utf-8"))
    else:
        an = analyze.analyze(x, title, min(a.max_seconds, MAX_S), a.bpm, a.meter)
        with open(os.path.join(a.out, f"{slug}.analysis.json"), "w", encoding="utf-8") as f:
            json.dump(an, f, indent=1)
    style = lights.auto_style(an) if a.style == "auto" else a.style
    print(f"{title}: {an['duration']:.0f} s, {an['bpm']} BPM, {len(an['sections'])} sezioni, stile luci {style}")
    an["title"] = title
    st = choreo.stations(a.poses); g = generate(an, a.drones, a.seed, style, st)
    t, pos, ph, info, ev, tr, rep, bad = (g[k] for k in ("t", "pos", "phrases", "info", "events", "traj", "report", "bad"))
    if bad:
        print(json.dumps(rep, indent=1)); sys.exit("regole non rispettate: " + ", ".join(bad))
    with open(base + ".skyc", "wb") as f:
        f.write(g["skyc"])
    prog, size, step, err = g["program"], g["size"], g["step"], g["err"]
    n = int(info["D"] * analyze.SR); y = x[:n].copy(); m = min(len(y), 3 * analyze.SR); y[len(y) - m:] *= np.linspace(1, 0, m)
    audio = analyze.wav_bytes(y)
    with open(os.path.join(a.out, slug + ".wav"), "wb") as f:
        f.write(audio)
    if a.click:
        k = np.arange(int(.03 * analyze.SR)) / analyze.SR; c = y * .6; downs = set(an["downbeat_index"])
        for i, b in enumerate(an["beats"]):
            p = int(b * analyze.SR)
            if p + len(k) < len(c):
                c[p:p + len(k)] += .4 * np.sin(2 * np.pi * (1800 if i in downs else 1000) * k) * np.exp(-k * 120)
        with open(os.path.join(a.out, slug + "_click.wav"), "wb") as f:
            f.write(analyze.wav_bytes(c))
    write_skyc(base + "_ANTEPRIMA_con_audio.skyc", title, an, tr, prog, info, audio)
    shutil.copyfile(os.path.join(os.path.dirname(os.path.abspath(__file__)), "play_at.py"), os.path.join(a.out, "play_at.py"))
    plot(base + ".png", title, an, t, pos, ev, ph, info, x)
    for p in ph:
        print(f"  {p['t0']:6.1f}-{p['t1']:6.1f}  {p['label']} en {p['energy']:.2f}  {p['figure']:<12} quarti di giro {p['k']:+d}")
    print(json.dumps(rep, indent=1, ensure_ascii=False))
    print(f"seed {info['seed']}, velocità/energia della musica: correlazione {info['corr']:.2f}, correzioni {info['iterations']}, segmenti da {step} s (errore {err * 1000:.1f} mm), file sul drone {size} byte\nscritto {base}.skyc")


if __name__ == "__main__":
    main()
