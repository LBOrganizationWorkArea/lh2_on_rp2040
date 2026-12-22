"""Song -> show for LightHouse Studio (the bridge's /api/show/*).

The page decodes the songs itself (any format the browser plays) and sends 16-bit mono PCM at 44.1 kHz;
here they are analysed once and kept, then every change of the options only re-plans the show.
"""
import hashlib, io, json, os, re, threading, time, zipfile
import numpy as np

try:
    from . import analyze, choreo, lights, make_show
except ImportError:                                      # imported with this folder on sys.path
    import analyze, choreo, lights, make_show

MAX_SONG_BYTES = 2 * analyze.SR * 600                    # 10 minutes of 16-bit mono
GAP_S = 1.0                                              # silence between two songs of a playlist
PLAY_AT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "play_at.py")


def info_variant(g):
    return g["info"].get("variant")


def _slug(text):
    return re.sub(r"[^a-z0-9]+", "_", text.lower()).strip("_")[:60] or "show"


class ShowService:
    def __init__(self):
        self.lock = threading.Lock()                     # one analysis / generation at a time (CPU)
        self.songs = {}                                  # id -> {name, pcm (int16), analysis}
        self.shows = {}                                  # id -> finished show (last few)

    # -------------------------------------------------------------- songs
    def add_song(self, name, pcm_bytes):
        if not pcm_bytes or len(pcm_bytes) > MAX_SONG_BYTES or len(pcm_bytes) % 2:
            raise ValueError("song missing, odd-sized or longer than 10 minutes")
        sid = hashlib.sha1(pcm_bytes).hexdigest()[:16]
        if sid not in self.songs:
            pcm = np.frombuffer(pcm_bytes, "<i2").copy()
            title = re.sub(r"\s*\([^)]*remaster[^)]*\)", "", os.path.splitext(os.path.basename(name or "song"))[0], flags=re.I).strip() or "song"
            with self.lock:
                t0 = time.time()
                an = analyze.analyze(pcm.astype(np.float64) / 32768, title, make_show.MAX_S)
            self.songs[sid] = {"name": title, "pcm": pcm, "analysis": an, "seconds": round(time.time() - t0, 1)}
            while len(self.songs) > 12:                   # forget the oldest
                self.songs.pop(next(iter(self.songs)))
        s = self.songs[sid]; an = s["analysis"]
        return {"id": sid, "title": s["name"], "duration": an["duration"], "bpm": an["bpm"],
                "sections": len(an["sections"]), "analysis_s": s["seconds"]}

    def has(self, ids):
        return [i for i in ids if i not in self.songs]

    # -------------------------------------------------------------- shows
    def make(self, req):
        ids = req.get("songs") or []
        missing = self.has(ids)
        if not ids or missing:
            raise KeyError("songs not loaded: " + ", ".join(missing or ["none"]))
        an, offsets = analyze.merge([self.songs[i]["analysis"] for i in ids], GAP_S)
        cut = an["duration"] > make_show.MAX_S
        an = analyze.cut(an, make_show.MAX_S)
        n = 2 if int(req.get("drones", 2)) == 2 else 1
        style = req.get("style") or "auto"
        style = lights.auto_style(an) if style == "auto" else style
        if style not in lights.STYLES:
            raise ValueError("unknown light style " + style)
        clamp = lambda v, lo, hi, d: float(min(hi, max(lo, float(req.get(v, d)))))
        opts = {"speed": clamp("speed", .5, 1.5, 1), "size": clamp("size", .5, 1.4, 1), "height": clamp("height", -.6, .4, 0),
                "overrides": {str(k): v for k, v in (req.get("overrides") or {}).items() if v in choreo.NAMES}}
        a_world = [float(v) for v in req.get("a_world", [choreo.A_WORLD_X, 0.0])][:2]
        st = choreo.stations(choreo.POSES, a_world)
        with self.lock:
            t0 = time.time()
            v = req.get("variant")
            g = make_show.generate(an, n, max(1, int(req.get("seed", 1))), style, st, opts, None if v is None else int(v))
            took = time.time() - t0
        sid = hashlib.sha1(json.dumps([ids, n, style, opts, req.get("seed"), info_variant(g), a_world], sort_keys=True).encode()).hexdigest()[:12]
        title = an["title"]
        self.shows[sid] = {"g": g, "an": an, "ids": ids, "offsets": offsets, "title": title, "n": n}
        while len(self.shows) > 6:
            self.shows.pop(next(iter(self.shows)))
        t, pos, info = g["t"], g["pos"], g["info"]
        step = max(1, int(round(.1 / (t[1] - t[0]))))       # 10 samples a second for the 3D preview
        r3 = lambda v: [round(float(x), 3) for x in v]
        return {
            "id": sid, "title": title, "duration": info["D"], "drones": n, "style": style, "styles": list(lights.STYLES),
            "ok": not g["bad"], "bad": g["bad"], "report": g["report"], "fc_bytes": g["size"], "seconds": round(took, 1),
            "corr": round(info["corr"], 2), "seed": info["seed"], "variant": info["variant"],
            "speed_mean": round(float(np.mean([np.linalg.norm(np.gradient(X, t, axis=0), axis=1)[(t > 15) & (t < info["t1"])].mean() for X in pos.values()])), 3), "options": opts, "a_world": a_world, "cut": cut,
            "songs": [{"id": i, "title": self.songs[i]["name"], "start": o, "duration": self.songs[i]["analysis"]["duration"]}
                      for i, o in zip(ids, offsets)],
            "stations": [r3(s) for s in st],
            "limits": {"x": choreo.XMAX, "y": choreo.YMAX, "zmin": choreo.ZMIN, "zmax": choreo.ZMAX, "vxy": choreo.V_XY,
                       "vz": choreo.V_Z, "acc": choreo.A_MAX, "home": choreo.HOME},
            "sample_dt": round(float(t[step] - t[0]), 4),
            "pos": {k: [r3(p) for p in X[::step]] for k, X in pos.items()},
            "lights": {k: [[round(a, 3), round(b, 3), h == "set", list(c)] for a, b, h, c in e] for k, e in g["events"].items()},
            "phrases": [{"t0": round(p["t0"], 2), "t1": round(p["t1"], 2), "figure": p["figure"], "auto": p["auto"],
                         "chosen": p["chosen"], "label": p["label"], "energy": p["energy"], "quarters": p["k"]} for p in g["phrases"]],
            "figures": {k: v for k, v in choreo.FIGURES.items() if not (n == 2 and k == "otto")},
            "sections": an["sections"], "beats": an["beats"], "downbeats": an["downbeat_index"],
        }

    def file(self, sid, kind):
        """(file name, bytes) of a finished show: skyc, preview (skyc with the music), wav, play_at."""
        s = self.shows.get(sid)
        if not s:
            raise KeyError("show not found: make it again")
        g, base = s["g"], f"{_slug(s['title'])}_{s['n']}d"
        if g["bad"]:
            raise ValueError("this show breaks the rules: " + ", ".join(g["bad"]))
        if kind == "skyc":
            return base + ".skyc", g["skyc"]
        if kind == "play_at":
            return "play_at.py", open(PLAY_AT, "rb").read()
        audio = self._audio(s)
        if kind == "wav":
            return _slug(s["title"]) + ".wav", audio
        if kind == "preview":
            out = io.BytesIO()
            make_show.write_skyc(out, s["title"], s["an"], g["traj"], g["program"], g["info"], audio)
            return base + "_ANTEPRIMA_con_audio.skyc", out.getvalue()
        raise KeyError("unknown file " + kind)

    def _audio(self, s):
        """The playlist as the show plays it: songs trimmed to their analysis, the gaps, a fade at the end."""
        parts, sr = [], analyze.SR
        for k, i in enumerate(s["ids"]):
            pcm = self.songs[i]["pcm"].astype(np.float64) / 32768
            parts.append(pcm[:int(self.songs[i]["analysis"]["duration"] * sr)])
            if k + 1 < len(s["ids"]):
                parts.append(np.zeros(int(GAP_S * sr)))
        y = np.concatenate(parts)[:int(s["g"]["info"]["D"] * sr)]
        m = min(len(y), 3 * sr); y[len(y) - m:] *= np.linspace(1, 0, m)
        return analyze.wav_bytes(y)
