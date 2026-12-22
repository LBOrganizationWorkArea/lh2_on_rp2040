"""Play the show music at the start time set in Skybrush Live (Windows, same PC as the server).

    python play_at.py 15:30:00 song.wav        or        python play_at.py +60 song.wav
Ctrl+C stops the music.
"""
import datetime as dt, sys, time, wave, winsound

now = dt.datetime.now(); arg, wav = sys.argv[1:3]
if arg.startswith("+"):
    when = (now + dt.timedelta(seconds=float(arg[1:]) + 1)).replace(microsecond=0)
else:
    h, m, s = (int(v) for v in arg.split(":")); when = now.replace(hour=h, minute=m, second=s, microsecond=0)
    if when < now:
        sys.exit(f"{arg} is already past")
with wave.open(wav) as w:
    length = w.getnframes() / w.getframerate()
print(f"{wav} ({length:.0f} s) starts at {when:%H:%M:%S}"); start, last = when.timestamp(), None
while start - time.time() > .25:
    left = int(start - time.time())
    if left != last and (left < 11 or left % 10 == 0):
        print(f"  T-{left} s", flush=True); last = left
    time.sleep(.05)
while time.time() < start:
    pass
winsound.PlaySound(wav, winsound.SND_FILENAME | winsound.SND_ASYNC)
try:
    time.sleep(length + 1)
except KeyboardInterrupt:
    pass
winsound.PlaySound(None, 0)
