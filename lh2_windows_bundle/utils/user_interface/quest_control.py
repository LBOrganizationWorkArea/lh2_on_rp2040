"""Flying the drones from the Meta Quest (quest_vr.html), through the Skybrush Server INDOOR.

    headset --POST cmd--> quest_server.py --> FlightControl (here) --X-LH2-CMD--> Skybrush Server --> drone

Every command is checked here, on the PC, whatever the headset says: off until switched on in LightHouse
Studio, one headset at a time, target inside the room limits, away from the person wearing the headset and
from the other drones, lighthouse position fresh and in agreement with the EKF. The server (extension
lh2_indoor, "allow_commands") then checks the drone itself and never acts against the pilot's radio.
The drone does not avoid obstacles: the headset compares the straight path with the 3D model of the room,
which is the only check that is not done here (the PC part does not know the model).

While a drone flies to a target it is stopped if the headset goes silent, the position is lost or the person
walks onto its way.

Manual control ("jog"): while a stick is held the headset sends the wanted velocity a few times a second; here it
becomes a target a little ahead of the drone, kept inside the limits (it slides along the edges of the area and stops
before the person and the other drones), and the server stops the drone when the messages stop."""
import math
import threading
import time
from collections import deque

DEFAULTS = {"climb": 1.0, "z_min": 0.4, "z_max": 3.0, "speed": 0.4, "person": 1.0, "gap": 0.8}
BOUNDS = {"climb": (0.3, 2.0), "z_min": (0.15, 2.5), "z_max": (0.5, 3.0), "speed": (0.1, 1.0),
          "person": (0.8, 3.0), "gap": (0.5, 3.0)}
AREA_SIDE_M, AREA_PAST_M = 1.5, 0.5     # default flight area: see default_area
AREA_BEYOND_M = 3.0            # how far outside the stations the area may be set
HEADSET_LOST_S = 1.5           # no sign of life from the headset for longer: stop the drones it is moving
LEASE_S = 5.0                  # then another headset may take over
POSITION_MAX_AGE_S = 0.5       # lighthouse position, for a new command
POSITION_LOST_S = 1.0          # the same during a movement
AGREE_M = 0.15                 # EKF against lighthouse
MAX_SHIFT_M = 0.5              # horizontal shift between the two frames: more is a wrong setup
EKF_LAG_S = 0.8                # the EKF position may be this much older than the lighthouse one
JOG_AHEAD_S = 1.1              # manual control: the target is where the drone would be after this time
JOG_OUTSIDE_M = 0.15           # farther than this outside the limits the drone may only come back
JOG_LOST_S = 0.6               # no stick message for longer: stop (the server does the same)


class Refused(ValueError):
    """The command is not done; the text is for the person in the headset."""


def default_area(origins):
    """[xmin, xmax, ymin, ymax] from the positions of the stations: AREA_PAST_M past the outer ones (the room is
    seen up to there); across stations that stand in a row (no room between them) AREA_SIDE_M to each side of the
    row. None without stations."""
    if len(origins) < 2:
        return None
    out = []
    for k in range(2):
        low, high = min(o[k] for o in origins), max(o[k] for o in origins)
        if high - low >= 2 * AREA_SIDE_M:
            out += [low - AREA_PAST_M, high + AREA_PAST_M]
        else:
            out += [(low + high) / 2 - AREA_SIDE_M, (low + high) / 2 + AREA_SIDE_M]
    return [round(v, 2) for v in out]


def closest(a, b, p, axes=3):
    """Distance of point p from the segment a-b, in space or (axes=2) seen from above."""
    d = [b[k] - a[k] for k in range(axes)]
    length2 = sum(v * v for v in d)
    t = 0.0 if length2 < 1e-9 else max(0.0, min(1.0, sum((p[k] - a[k]) * d[k] for k in range(axes)) / length2))
    return math.sqrt(sum((a[k] + t * d[k] - p[k]) ** 2 for k in range(axes)))


class Frame:
    """EKF minus lighthouse position of one drone, in room axes. The EKF can put its zero elsewhere (the height
    above all: up to 1 m seen in flight): targets are sent with this offset, measured while the drone is still."""

    def __init__(self):
        self.path = deque(maxlen=60)         # (time, lighthouse position)
        self.raw = deque(maxlen=20)          # (time, EKF - lighthouse)
        self.offset = None
        self.gap = None
        self.count = self.ekf = self.armed = None

    def update(self, drone, now):
        if drone["armed"] != self.armed:     # the EKF may move its zero when it arms
            self.armed = drone["armed"]
            self.reset()
        pos, ekf = drone["pos"], drone["ekf_pos"]
        if pos and pos.get("count") != self.count and pos.get("age") is not None:
            self.count = pos.get("count")
            self.path.append((now - pos["age"], tuple(pos[k] for k in "xyz")))
        if not ekf or ekf.get("age") is None or ekf["age"] > 1.0:
            self.gap = None
            return
        here = tuple(ekf[k] for k in "xyz")
        if here == self.ekf:
            return
        self.ekf = here
        at = now - ekf["age"]
        near = [p for t, p in self.path if at - EKF_LAG_S <= t <= at + 0.1]
        if not near:
            self.gap = None
            return
        if len(near) >= 4 and all(max(p[k] for p in near) - min(p[k] for p in near) < 0.10 for k in range(3)):
            self.raw.append((now, tuple(here[k] - sum(p[k] for p in near) / len(near) for k in range(3))))
            recent = [o for t, o in self.raw if now - t < 3.0]
            if len(recent) >= 8:
                middle = tuple(sorted(o[k] for o in recent)[len(recent) // 2] for k in range(3))
                if max(math.dist(o, middle) for o in recent) < 0.15:
                    self.offset = middle
        if self.offset is not None:
            self.gap = min(math.dist(here, tuple(a + b for a, b in zip(p, self.offset))) for p in near)

    def reset(self):
        self.raw.clear()
        self.offset = self.gap = None


class FlightControl:
    """swarm: SwarmClient (state of the drones, command()). to_ned: room -> EKF frame. origins: positions of the
    calibrated stations (room)."""

    def __init__(self, swarm, to_ned, origins):
        self.swarm, self.to_ned, self.origins = swarm, to_ned, origins
        self.area = default_area(origins)    # where targets may go, changed from the PC
        self.lock = threading.RLock()
        self.allowed = False                 # never remembered: switched on each time, on the PC
        self.settings = dict(DEFAULTS, obstacles=True)   # obstacles: checked by the headset on the room model
        self.holder, self.holder_at, self.me = None, 0.0, None
        self.frames, self.targets, self.bad = {}, {}, {}
        self.log = deque(maxlen=30)
        threading.Thread(target=self._watch, daemon=True).start()

    # ── for the PC
    def configure(self, data):
        """{"allowed": bool, "area": [xmin, xmax, ymin, ymax], and any of DEFAULTS}"""
        new = dict(self.settings)
        for name, (low, high) in BOUNDS.items():
            if data.get(name) not in (None, ""):
                value = float(data[name])
                if not math.isfinite(value):
                    raise ValueError(name)
                new[name] = min(high, max(low, value))
        if new["z_max"] < new["z_min"] + 0.2:
            raise ValueError("the maximum height must be at least 0.2 m above the minimum")
        area = self.area
        if data.get("area") is not None:
            if not self.origins:
                raise ValueError("the stations are not calibrated")
            area = [float(v) for v in data["area"]]
            if len(area) != 4 or not all(math.isfinite(v) for v in area):
                raise ValueError("flight area")
            for k in range(2):
                low, high = min(o[k] for o in self.origins) - AREA_BEYOND_M, max(o[k] for o in self.origins) + AREA_BEYOND_M
                area[2 * k], area[2 * k + 1] = (min(high, max(low, v)) for v in area[2 * k:2 * k + 2])
            if area[1] - area[0] < 0.3 or area[3] - area[2] < 0.3:
                raise ValueError("the flight area is empty: the maximum must be above the minimum")
        if "obstacles" in data:
            new["obstacles"] = bool(data["obstacles"])
        with self.lock:
            self.settings, self.area = new, area
            if "allowed" in data and bool(data["allowed"]) != self.allowed:
                self.allowed = bool(data["allowed"])
                self._say("commands from the headset " + ("ON" if self.allowed else "OFF"))
                if not self.allowed:
                    self._stop_moving("commands switched off on the PC")
                    self.holder = None

    def public(self):
        """What the headset and the editor show."""
        with self.lock:
            return {"allowed": self.allowed, **self.settings, "area": self.area}

    def status(self):
        with self.lock:
            live = self.holder is not None and time.monotonic() - self.holder_at < HEADSET_LOST_S
            return {**self.public(), "headset": live, "log": [f"{t} {text}" for t, text in list(self.log)[-6:]]}

    def _say(self, text):
        print(f"Quest control: {text}", flush=True)
        self.log.append((time.strftime("%H:%M:%S"), text))

    # ── for the headset
    def alive(self, client, me=None):
        """Sign of life of the headset that commands (a few times a second, only while its picture moves), with
        the place of the person in the room."""
        now = time.monotonic()
        with self.lock:
            if not self.allowed:
                return False
            if self.holder != client:
                if self.holder is not None and now - self.holder_at < LEASE_S:
                    return False
                self.holder = client
            self.holder_at = now
            if me is not None:
                self.me = self._point(me)
            return True

    def command(self, client, data):
        op, drone_id = data.get("op"), str(data.get("id") or "")
        if op == "stop":                     # always possible, whoever asks
            return self._stop(drone_id)
        with self.lock:
            if not self.allowed:
                raise Refused("Commands are off: switch them on in LightHouse Studio")
            if not self.alive(client, data.get("me")):
                raise Refused("Another headset has the commands")
            drones = {str(d["id"]): d for d in self._drones()}
            drone = drones.get(drone_id)
            if drone is None or not drone["connected"]:
                raise Refused("This drone is not connected")
            others = [d for k, d in drones.items() if k != drone_id and d["connected"]]
            if op == "led":
                color = data.get("color")
                if color is not None:
                    color = [max(0, min(255, int(c))) for c in color]
                    if len(color) != 3:
                        raise ValueError("color")
                request = {"op": "led", "color": color}
            elif op == "land":
                request = {"op": "land"}
            elif op == "takeoff":
                climb = self.settings["climb"]
                here = self._position(drone)
                if drone["armed"]:
                    raise Refused("It is already flying")
                self._free(here, (here[0], here[1], here[2] + climb), self._person(data), others)
                request = {"op": "takeoff", "climb": climb}
            elif op == "jog" and data.get("stop"):
                if not (self.targets.get(drone_id) or {}).get("jog"):
                    return {"seq": None}
                request = {"op": "jog", "stop": True}
            elif op == "jog":
                v = self._point(data.get("v"))
                here = self._position(drone)
                if not drone["armed"]:
                    raise Refused("It is not flying")
                frame = self._frame(drone_id)
                speed = math.sqrt(sum(c * c for c in v))
                if speed > self.settings["speed"]:
                    v = [c * self.settings["speed"] / speed for c in v]
                target = self._jog_target(here, v, self._person(data), others)
                shifted = [a + b for a, b in zip(target, frame.offset)]
                request = {"op": "jog", "target": [round(c, 4) for c in self.to_ned(*shifted)],
                           "speed": round(max(0.1, min(speed, self.settings["speed"])), 3)}
            elif op == "goto":
                target = self._point(data.get("target"))
                here = self._position(drone)
                if not drone["armed"]:
                    raise Refused("It is not flying")
                frame = self._frame(drone_id)
                self._free(here, target, self._person(data), others)
                shifted = [a + b for a, b in zip(target, frame.offset)]
                request = {"op": "goto", "target": [round(v, 4) for v in self.to_ned(*shifted)], "speed": self.settings["speed"]}
            else:
                raise ValueError("unknown command")
            try:
                seq = self.swarm.command(drone_id, request)
            except (RuntimeError, OSError, ValueError) as error:
                self._say(f"{drone_id} {op}: {error}")
                raise Refused(str(error)) from None
            jogging = (self.targets.get(drone_id) or {}).get("jog")
            self.targets.pop(drone_id, None)
            if op == "goto":
                self.targets[drone_id] = {"seq": seq, "p": target, "at": time.monotonic()}
            if op == "jog":
                if not data.get("stop"):
                    self.targets[drone_id] = {"seq": seq, "p": target, "at": time.monotonic(), "jog": True}
                    if not jogging:
                        self._say(f"{drone_id} manual control")
                return {"seq": seq}
            if op != "led":
                self._say(f"{drone_id} {op}" + (f" {target[0]:.2f} {target[1]:.2f} {target[2]:.2f}" if op == "goto" else ""))
            return {"seq": seq}

    def _frame(self, drone_id):
        frame = self.frames.get(drone_id)
        if frame is None or frame.offset is None or frame.gap is None:
            raise Refused("Wait: it must hover still for a moment")
        if math.hypot(frame.offset[0], frame.offset[1]) > MAX_SHIFT_M or frame.gap > AGREE_M:
            raise Refused("EKF and lighthouse positions do not agree")
        return frame

    def _jog_target(self, here, v, person, others):
        """Where the drone should be after JOG_AHEAD_S at velocity v, kept inside the limits: along the edges of
        the area and of the heights it slides, towards the person or another drone it stops at the distance."""
        s, area = self.settings, self.area
        if area is None:
            raise Refused("The stations are not calibrated: no flight area")
        t = [here[k] + v[k] * JOG_AHEAD_S for k in range(3)]
        bounds = [(area[0], area[1]), (area[2], area[3]), (s["z_min"], s["z_max"])]
        for k, (low, high) in enumerate(bounds):
            # Well outside (e.g. below z_min after the take-off): only back in. Just past the edge, from braking
            # late or from noise, the edge holds: starting from the drone the limit would creep outwards.
            low = here[k] if here[k] < low - JOG_OUTSIDE_M else low
            high = here[k] if here[k] > high + JOG_OUTSIDE_M else high
            t[k] = max(low, min(high, t[k]))
        near = [(person, s["person"], 2)]
        for other in others:
            p = other["pos"]
            if not p:
                if other["armed"]:
                    raise Refused(f"Drone {other['id']} is on and its position is unknown")
                continue
            near.append(((p["x"], p["y"], p["z"]), s["gap"], 2 if other["armed"] else 3))
            going = self.targets.get(str(other["id"]))
            if going:
                near.append((going["p"], s["gap"], 2 if other["armed"] else 3))
        for q, limit, axes in near:
            # bad: inside the limit and nearer than now. The move (in plan, or in space for a parked drone) is
            # shortened to the last good point: it stops at the limit, or slides past.
            now = math.dist(here[:axes], q[:axes])
            edge = limit if now > limit - JOG_OUTSIDE_M else now - 0.01   # as for the area: no creeping inwards
            bad = lambda p: math.dist(p[:axes], q[:axes]) < edge  # noqa: E731
            if not bad(t):
                continue
            part = lambda f: [here[k] + f * (t[k] - here[k]) if k < axes else t[k] for k in range(3)]  # noqa: E731
            low, high = 0.0, 1.0
            for _ in range(12):
                mid = (low + high) / 2
                low, high = (low, mid) if bad(part(mid)) else (mid, high)
            t = part(low)
        return tuple(t)

    def target_of(self, drone_id):
        with self.lock:
            target = self.targets.get(str(drone_id))
            return [round(v, 3) for v in target["p"]] if target else None

    def _stop(self, drone_id):
        """Stops one drone, or ("") all those in GUIDED. No other check: stopping must always work."""
        done, errors = [], []
        with self.lock:
            for d in self._drones():
                if str(d["id"]) != drone_id and (drone_id or not self._flies(d)):
                    continue
                self.targets.pop(str(d["id"]), None)
                try:
                    self.swarm.command(d["id"], {"op": "hold"})
                    done.append(str(d["id"]))
                except (RuntimeError, OSError, ValueError) as error:
                    errors.append(f"{d['id']}: {error}")
            self._say("STOP " + (", ".join(done) or "nothing to stop") + ("; " + "; ".join(errors) if errors else ""))
        if errors:
            raise Refused("; ".join(errors))
        return {"stopped": done}

    # ── checks
    def _drones(self):
        snapshot = self.swarm.snapshot()
        if not snapshot["connected"]:
            raise Refused("No link with the Skybrush Server")
        return snapshot["drones"]

    @staticmethod
    def _flies(drone):
        busy = (drone.get("cmd") or {}).get("state") == "running"
        return busy or (drone["armed"] and drone["mode"] in ("guided", "land"))

    @staticmethod
    def _point(value):
        try:
            point = tuple(float(v) for v in value)
        except (TypeError, ValueError):
            raise ValueError("point") from None
        if len(point) != 3 or not all(math.isfinite(v) for v in point):
            raise ValueError("point")
        return point

    def _person(self, data):
        if data.get("me") is None:
            raise Refused("Put the axes on the real room first")
        return self._point(data["me"])

    def _position(self, drone):
        pos = drone["pos"]
        if not pos or pos.get("age") is None or pos["age"] > POSITION_MAX_AGE_S:
            raise Refused("No fresh lighthouse position")
        if not drone["ekf_ok"]:
            raise Refused("The EKF is not ready")
        return tuple(pos[k] for k in "xyz")

    def _free(self, start, end, person, others):
        s = self.settings
        if not s["z_min"] - 0.02 <= end[2] <= s["z_max"] + 0.02:
            raise Refused(f"Height {end[2]:.2f} m: allowed {s['z_min']:.2f} to {s['z_max']:.2f} m")
        area = self.area
        if area is None:
            raise Refused("The stations are not calibrated: no flight area")
        if not (area[0] - 0.02 <= end[0] <= area[1] + 0.02 and area[2] - 0.02 <= end[1] <= area[3] + 0.02):
            raise Refused("Outside the flight area")
        # Someone already too close may only be left: the path must not come nearer than it starts.
        if closest(start, end, person, 2) < min(s["person"], math.dist(start[:2], person[:2]) - 0.02):
            raise Refused(f"It would pass less than {s['person']:.1f} m from you")
        if math.dist(end[:2], person[:2]) < s["person"]:
            raise Refused(f"Less than {s['person']:.1f} m from you")
        for other in others:
            name, p = str(other["id"]), other["pos"]
            if not p:
                if other["armed"]:
                    raise Refused(f"Drone {name} is on and its position is unknown")
                continue
            points = [tuple(p[k] for k in "xyz")]
            going = self.targets.get(name)
            if going:
                points.append(going["p"])
            # Above or below a flying drone is as bad as beside it (propeller wash); a parked one is an obstacle.
            axes = 2 if other["armed"] else 3
            for q in points:
                if closest(start, end, q, axes) < min(s["gap"], math.dist(start[:axes], q[:axes]) - 0.02):
                    raise Refused(f"Less than {s['gap']:.1f} m from drone {name}")
            if going and closest(points[0], points[1], end, 2) < s["gap"]:
                raise Refused(f"On the way of drone {name}")

    # ── during the flight
    def _stop_moving(self, reason):
        for name in list(self.targets):
            self._stop_one(name, reason)

    def _watch(self):
        while True:
            time.sleep(0.1)
            try:
                with self.lock:
                    self._check(time.monotonic())
            except Exception as error:       # never leave the watch
                print(f"Quest control: {error!r}", flush=True)
                time.sleep(0.5)

    def _check(self, now):
        snapshot = self.swarm.snapshot()
        drones = {str(d["id"]): d for d in snapshot["drones"]} if snapshot["connected"] else {}
        for name in [n for n in self.frames if n not in drones]:
            del self.frames[name]
        for name, drone in drones.items():
            self.frames.setdefault(name, Frame()).update(drone, now)
        for name, target in list(self.targets.items()):
            drone = drones.get(name)
            if drone is None:                # the server stops it by itself when nobody asks for its state
                if now - target["at"] > 5.0:
                    del self.targets[name]
                continue
            cmd = drone.get("cmd") or {}
            if cmd.get("seq") == target["seq"] and cmd.get("state") != "running":
                del self.targets[name]
                if cmd.get("state") != "done" or not target.get("jog"):
                    self._say(f"{name} " + ("arrived" if cmd.get("state") == "done" else f"{cmd.get('op')}: {cmd.get('text')}"))
                continue
            pos = drone["pos"]
            lost = not pos or pos.get("age") is None or pos["age"] > POSITION_LOST_S or not drone["ekf_ok"]
            self.bad[name] = self.bad.get(name) or now if lost else None
            if lost and now - self.bad[name] > 0.5:
                self._stop_one(name, "lighthouse position lost")
            elif now - self.holder_at > HEADSET_LOST_S:
                self._stop_one(name, "the headset does not answer")
            elif target.get("jog") and now - target["at"] > JOG_LOST_S:
                self.targets.pop(name, None)            # the stick was let go without a word: the server stops it too
            elif self.me and not lost:
                here, near = (pos["x"], pos["y"], pos["z"]), 0.7 * self.settings["person"]
                if closest(here, target["p"], self.me, 2) < min(near, math.dist(here[:2], self.me[:2]) - 0.05):
                    self._stop_one(name, "you are on its way")

    def _stop_one(self, name, reason):
        self.targets.pop(name, None)
        self._say(f"{name} stopped: {reason}")
        try:
            self.swarm.command(name, {"op": "hold"})
        except (RuntimeError, OSError, ValueError) as error:
            self._say(f"{name} stop not accepted: {error}")
