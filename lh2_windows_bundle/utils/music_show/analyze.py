"""Offline analysis of a song: beats, bars, sections, energy, chords, strong hits. numpy + scipy only.

The result is a plain dict (saved as <song>.analysis.json): correct beats or sections by hand there and
give the file back to make_show.py with --analysis.
"""
import io, os, shutil, subprocess, wave
import numpy as np
from scipy.ndimage import gaussian_filter1d, uniform_filter1d
from scipy.signal import find_peaks, stft

SR = 44100
NOTES = ["C", "C#", "D", "Eb", "E", "F", "F#", "G", "G#", "A", "Bb", "B"]


def decode(path, ffmpeg=None):
    """Any audio file -> mono float array at 44.1 kHz. WAV is read directly, the rest needs ffmpeg."""
    if path.lower().endswith(".wav"):
        with wave.open(path, "rb") as w:
            if w.getsampwidth() == 2 and w.getframerate() == SR:
                x = np.frombuffer(w.readframes(w.getnframes()), "<i2").astype(np.float64) / 32768
                return x.reshape(-1, w.getnchannels()).mean(1)
    exe = ffmpeg or os.environ.get("FFMPEG") or shutil.which("ffmpeg") or shutil.which("ffmpeg.exe")
    if not exe:
        raise SystemExit("ffmpeg not found: give it with --ffmpeg PATH (or use a 16-bit 44.1 kHz WAV)")
    with open(path, "rb") as f:          # through pipes: works for the Windows ffmpeg called from WSL too
        r = subprocess.run([exe, "-v", "error", "-i", "pipe:0", "-f", "s16le", "-ac", "1", "-ar", str(SR), "pipe:1"],
                           stdin=f, capture_output=True)
    x = np.frombuffer(r.stdout[:len(r.stdout) // 2 * 2], "<i2").astype(np.float64) / 32768
    if r.returncode or len(x) < SR:
        raise SystemExit("ffmpeg could not decode the song: " + r.stderr.decode(errors="replace")[-400:])
    return x


def wav_bytes(x):
    buf = io.BytesIO()
    with wave.open(buf, "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(SR)
        w.writeframes((np.clip(x, -1, 1) * 32767).astype("<i2").tobytes())
    return buf.getvalue()


def _track_beats(nov, fps, bpm_hint):
    """Tempo by autocorrelation, beats by dynamic programming (Ellis 2007)."""
    n = len(nov)
    spec = np.fft.rfft(nov, 2 * n); ac = np.fft.irfft(spec * np.conj(spec))[:n]
    lags = np.arange(int(fps * 60 / 200), int(fps * 60 / 45))
    bpm = 60 * fps / lags
    prior = np.exp(-.5 * (np.log2(bpm / (bpm_hint or 110)) / (.12 if bpm_hint else .9)) ** 2)
    score = ac[lags] * prior
    i = int(np.clip(score.argmax(), 1, len(lags) - 2))
    a, b, c = score[i - 1:i + 2]
    lag = lags[i] + .5 * (a - c) / (a - 2 * b + c)
    C, back = nov.copy(), np.full(n, -1)
    w = np.arange(int(lag / 2), int(2 * lag)); pen = -100 * np.log(w / lag) ** 2
    for k in range(w[0], n):
        p = k - w; m = np.searchsorted(-p, 0, side="right")   # p is decreasing: the first m are >= 0
        q = C[p[:m]] + pen[:m]; j = int(q.argmax())
        if q[j] > 0:
            C[k] += q[j]; back[k] = p[j]
    k = n - int(2 * lag) + int(C[-int(2 * lag):].argmax()); out = []
    while k >= 0:
        out.append(k); k = back[k]
    return np.array(out[::-1]) / fps


def _chords(chroma):
    """Most likely major / minor triad per beat, with a cost for changing (Viterbi)."""
    T = np.zeros((24, 12))
    for r in range(12):
        T[r, [r, (r + 4) % 12, (r + 7) % 12]] = 1; T[12 + r, [r, (r + 3) % 12, (r + 7) % 12]] = 1
    T = T - T.mean(1, keepdims=True); T /= np.linalg.norm(T, axis=1, keepdims=True)
    c = chroma - chroma.mean(1, keepdims=True); c /= np.linalg.norm(c, axis=1, keepdims=True) + 1e-9
    E = c @ T.T; cost = .35
    S, B = E[0].copy(), []
    for e in E[1:]:
        j = int(S.argmax()); stay = S >= S[j] - cost
        B.append(np.where(stay, np.arange(24), j)); S = np.where(stay, S, S[j] - cost) + e
    k = int(S.argmax()); out = [k]
    for b in B[::-1]:
        k = int(b[k]); out.append(k)
    return out[::-1]


def analyze(x, title, max_s=480.0, bpm_hint=None, meter=None):
    loud = np.sqrt(uniform_filter1d(x ** 2, SR // 4) + 1e-12)
    alive = np.nonzero(loud > loud.max() * 10 ** (-32 / 20))[0]
    end = min(alive[-1] / SR + 1.0, len(x) / SR, max_s)      # silence at the end is not show time
    y = x[:int(end * SR)]; y = y[:len(y) // 2 * 2].reshape(-1, 2).mean(1); sr = SR // 2
    H = 256; fps = sr / H
    f, _, Z = stft(y, sr, nperseg=1024, noverlap=1024 - H); M = np.log1p(100 * np.abs(Z))
    d = np.maximum(0, np.diff(M, axis=1, prepend=M[:, :1]))
    def flux(lo, hi):
        v = d[(f >= lo) & (f < hi)].sum(0); v = np.maximum(0, v - uniform_filter1d(v, int(fps))); return v / (v.std() + 1e-9)
    nov, low, high = flux(0, 1e5), flux(0, 160), flux(3000, 1e5)
    beats = _track_beats(nov, fps, bpm_hint)
    # carry the beats on to both ends of the song (quiet intro, fade-out)
    p0, p1 = np.median(np.diff(beats[:12])), np.median(np.diff(beats[-12:]))
    beats = np.concatenate([np.arange(beats[0] - p0, 0.0, -p0)[::-1], beats, np.arange(beats[-1] + p1, end, p1)])
    nb = len(beats) - 1
    idx = np.clip((beats * fps).astype(int), 0, M.shape[1] - 1)
    span = lambda A, i: A[..., idx[i]:max(idx[i] + 1, idx[i + 1])]
    peak = lambda v: np.array([v[max(0, i - 4):i + 5].max() for i in idx[:nb]])
    # chroma from a longer window
    f2, t2, Z2 = stft(y, sr, nperseg=8192, noverlap=8192 - 2048); P = np.abs(Z2)
    ok = (f2 > 65) & (f2 < 1600); pc = np.round(12 * np.log2(f2[ok] / 440) + 9).astype(int) % 12
    C2 = np.array([np.sqrt(P[ok][pc == k]).sum(0) for k in range(12)])
    i2 = np.searchsorted(t2, beats)
    chroma = np.array([C2[:, i2[i]:max(i2[i] + 1, i2[i + 1])].mean(1) for i in range(nb)])
    cn = chroma / (np.linalg.norm(chroma, axis=1, keepdims=True) + 1e-9)
    ch = _chords(chroma)
    # bars: the phase with the most bass hits and harmony changes on beat 1
    hc = np.r_[0, 1 - (cn[1:] * cn[:-1]).sum(1)]; z = lambda v: (v - v.mean()) / (v.std() + 1e-9)
    acc = z(hc) + .7 * z(peak(low)) + .3 * z(peak(nov))
    cand = {(m, p): acc[p::m].mean() * np.sqrt(m / 4) for m in ([meter] if meter else [4, 3]) for p in range(m)}
    m, ph = max(cand, key=lambda k: cand[k] + (.1 if k[0] == 4 else 0))
    # sections: novelty on the self-similarity matrix of beat features, moved to the nearest bar
    tim = np.array([span(M, i).mean(1)[1:400:8] for i in range(nb)])
    F = np.hstack([z(tim) / np.sqrt(tim.shape[1]), 1.2 * z(cn) / np.sqrt(12)]); F = gaussian_filter1d(F, 1.5, axis=0)
    S = F @ F.T; L = int(round(10 / np.median(np.diff(beats)))); g = np.arange(-L, L) + .5
    K = np.sign(g) * np.exp(-.5 * (g / (L / 2)) ** 2); K = np.outer(K, K); SP = np.pad(S, L)
    nv = np.array([(SP[i:i + 2 * L, i:i + 2 * L] * K).sum() for i in range(nb)])
    per = np.median(np.diff(beats)); pk, _ = find_peaks(nv, distance=max(1, int(10 / per)), prominence=.10 * nv.max())
    bars = np.arange(ph, nb, m)
    cut = sorted({int(bars[np.abs(bars - p).argmin()]) for p in pk})
    cut = [c for c in cut if beats[c] > 8 and beats[c] < end - 8]
    edges = [0] + cut + [nb]
    # energy of a section: loudness, rhythm, brightness; ranked inside the song
    db = np.array([20 * np.log10(np.sqrt((y[int(beats[i] * sr):max(int(beats[i] * sr) + 1, int(beats[i + 1] * sr))] ** 2).mean()) + 1e-5) for i in range(nb)])
    Mh = M[f > 2000].mean(0); hi = np.array([span(Mh, i).mean() for i in range(nb)])
    body = db > db.max() - 20
    e_beat = z(np.clip(db, np.percentile(db[body], 3), None)) + .7 * z(hi) + .5 * z(gaussian_filter1d(peak(nov), 4))
    e_beat = gaussian_filter1d(e_beat, 2)
    raw = np.array([np.median(e_beat[a:b]) for a, b in zip(edges[:-1], edges[1:])])
    e_sec = (raw - raw.min()) / (np.ptp(raw) + 1e-9)
    e_beat = np.clip((e_beat - np.percentile(e_beat, 5)) / (np.percentile(e_beat, 95) - np.percentile(e_beat, 5)), 0, 1)
    # the same letter for sections that sound alike: chroma sequences compared beat by beat, any bar offset
    labels, reps, G = [], [], gaussian_filter1d(z(cn), 1, axis=0)
    for a, b, e in zip(edges[:-1], edges[1:], e_sec):
        best, who = 0, None
        for n, (a2, b2, e2) in enumerate(reps):
            if abs(e - e2) > .35:                             # same chords but another intensity: another section
                continue
            for off in range(-4 * m, 4 * m + 1, m):
                q = np.arange(max(0, -off), min(b - a, b2 - a2 - off))
                if len(q) >= .6 * min(b - a, b2 - a2) and len(q) >= 2 * m:
                    u, v = G[a + q], G[a2 + off + q]
                    s = (u * v).sum() / (np.linalg.norm(u) * np.linalg.norm(v) + 1e-9)
                    if s > best:
                        best, who = s, n
        if best > .5:
            labels.append(chr(65 + who))
        else:
            labels.append(chr(65 + len(reps))); reps.append((a, b, e))
    # strong hits: percussive peaks well above their neighbourhood
    hp, _ = find_peaks(nov + high, height=np.percentile(nov + high, 98.5), distance=int(1.5 * fps))
    hits = [round(float(h / fps), 3) for h in hp if h / fps < end]
    minor = sum(k >= 12 for k in ch) / len(ch)
    r3 = lambda v: [round(float(q), 3) for q in v]
    return {"title": title, "duration": round(float(end), 2), "bpm": round(float(60 / per), 1), "meter": int(m),
            "minor_share": round(minor, 2), "beats": r3(beats), "downbeat_index": [int(b) for b in bars],
            "sections": [{"start": round(float(beats[a]) if a else 0.0, 2), "label": l, "energy": round(float(e), 2)}
                         for a, l, e in zip(edges[:-1], labels, e_sec)],
            "energy_per_beat": r3(e_beat), "accent_per_beat": r3(np.clip(peak(nov) / np.percentile(peak(nov), 95), 0, 1)),
            "chords": [NOTES[k % 12] + ("m" if k >= 12 else "") for k in ch], "hits": hits}


def merge(analyses, gap=1.0):
    """Several songs one after the other (gap seconds of silence between them) as one analysis.
    Section letters get the song number in front (1A, 2A...): a chorus of song 2 is not the one of song 1."""
    if len(analyses) == 1:
        return analyses[0], [0.0]
    out = {"title": " + ".join(a["title"] for a in analyses), "beats": [], "downbeat_index": [], "sections": [],
           "energy_per_beat": [], "accent_per_beat": [], "chords": [], "hits": []}
    offsets, t = [], 0.0
    for k, a in enumerate(analyses):
        offsets.append(t); nb = len(out["beats"])
        out["beats"] += [round(b + t, 3) for b in a["beats"]]
        out["downbeat_index"] += [i + nb for i in a["downbeat_index"]]
        out["sections"] += [{**s, "start": round(s["start"] + t, 2), "label": f"{k + 1}{s['label']}", "song": k} for s in a["sections"]]
        for key in ("energy_per_beat", "accent_per_beat", "chords"):
            out[key] += a[key]
        out["hits"] += [round(h + t, 3) for h in a["hits"]]
        t += a["duration"] + (gap if k + 1 < len(analyses) else 0)
    w = [a["duration"] for a in analyses]
    out.update(duration=round(t, 2), bpm=max(a["bpm"] for a in analyses), meter=analyses[0]["meter"],
               minor_share=round(sum(a["minor_share"] * d for a, d in zip(analyses, w)) / sum(w), 2))
    return out, offsets


def cut(an, end):
    """The analysis shortened to `end` seconds (the playlist is longer than a show may be)."""
    if an["duration"] <= end:
        return an
    nb = int(np.searchsorted(an["beats"], end))
    a = {**an, "duration": round(end, 2), "beats": an["beats"][:nb + 1]}
    a["downbeat_index"] = [i for i in an["downbeat_index"] if i < nb]
    a["sections"] = [s for s in an["sections"] if s["start"] < end - 8] or an["sections"][:1]
    for key in ("energy_per_beat", "accent_per_beat", "chords"):
        a[key] = an[key][:nb]
    a["hits"] = [h for h in an["hits"] if h < end]
    return a
