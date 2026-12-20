"""Meta Quest link of LightHouse Studio: an HTTPS server on the local network that serves the VR page
(quest_vr.html), the 3D room and the live drones to the headset's browser.

WebXR only runs on a secure page, so the server makes itself a self-signed certificate (the headset
shows a warning the first time). Standard library only: the embedded Python of the desktop app has
no certificate tools.

It is separate from the bridge's own API: the headset only reads, except for the "cmd" address, whose
flight commands all go through quest_control.py (off until switched on in LightHouse Studio, checked there,
sent through the Skybrush Server). Every address contains a six-digit code (the room scan is private).
"""

import base64
import datetime
import hashlib
import ipaddress
import json
import os
import secrets
import socket
import ssl
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from quest_control import Refused

_HERE = os.path.dirname(os.path.abspath(__file__))
PORTS = range(8443, 8453)
RATE_HZ = 30                       # drone positions sent to the headset
HEADSET_TIMEOUT_S = 6.0            # a headset that stops reporting for longer is gone
MAX_FILE = 300 * 1024 * 1024
UPLOADS = {"three.module.js": "text/javascript; charset=utf-8", "room.bin": "application/octet-stream"}


# ── self-signed certificate (RSA 2048, SHA-256), written by hand in DER ──────────────────────────
def _der(tag, body):
    n = len(body)
    size = bytes([n]) if n < 128 else (lambda b: bytes([0x80 | len(b)]) + b)(n.to_bytes((n.bit_length() + 7) // 8, "big"))
    return bytes([tag]) + size + body


def _seq(*parts):
    return _der(0x30, b"".join(parts))


def _int(value):
    return _der(0x02, value.to_bytes(value.bit_length() // 8 + 1, "big"))


def _oid(text):
    n = [int(x) for x in text.split(".")]
    out = bytes([40 * n[0] + n[1]])
    for v in n[2:]:
        chunk = [v & 0x7F]
        while v := v >> 7:
            chunk.append(0x80 | (v & 0x7F))
        out += bytes(reversed(chunk))
    return _der(0x06, out)


def _is_prime(n, rounds=40):
    for p in (3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47):
        if n % p == 0:
            return n == p
    d, r = n - 1, 0
    while d % 2 == 0:
        d, r = d // 2, r + 1
    for _ in range(rounds):                              # Miller-Rabin
        x = pow(secrets.randbelow(n - 3) + 2, d, n)
        if x in (1, n - 1):
            continue
        for _ in range(r - 1):
            x = x * x % n
            if x == n - 1:
                break
        else:
            return False
    return True


def _prime(bits):
    while True:
        n = secrets.randbits(bits) | (3 << (bits - 2)) | 1   # two top bits set: the product has 2 * bits
        if n % 65537 != 1 and _is_prime(n):
            return n


def make_certificate(addresses):
    """(certificate PEM, private key PEM) for these IP addresses, valid ten years."""
    e = 65537
    p = _prime(1024)
    q = _prime(1024)
    while q == p:
        q = _prime(1024)
    n, d = p * q, pow(e, -1, (p - 1) * (q - 1))
    key = _seq(_int(0), _int(n), _int(e), _int(d), _int(p), _int(q), _int(d % (p - 1)), _int(d % (q - 1)), _int(pow(q, -1, p)))
    null = _der(0x05, b"")
    sha_rsa = _seq(_oid("1.2.840.113549.1.1.11"), null)
    public = _seq(_seq(_oid("1.2.840.113549.1.1.1"), null), _der(0x03, b"\0" + _seq(_int(n), _int(e))))
    name = _seq(_der(0x31, _seq(_oid("2.5.4.3"), _der(0x0C, b"LightHouse Studio"))))
    now = datetime.datetime.now(datetime.timezone.utc)
    when = lambda t: _der(0x18, t.strftime("%Y%m%d%H%M%SZ").encode()) if t.year >= 2050 else _der(0x17, t.strftime("%y%m%d%H%M%SZ").encode())
    validity = _seq(when(now - datetime.timedelta(days=1)), when(now + datetime.timedelta(days=3650)))
    names = _der(0x82, b"localhost") + b"".join(_der(0x87, ipaddress.ip_address(a).packed) for a in addresses)
    extensions = _der(0xA3, _seq(_seq(_oid("2.5.29.17"), _der(0x04, _seq(names)))))
    body = _seq(_der(0xA0, _int(2)), _int(secrets.randbits(120) | 1), sha_rsa, name, validity, name, public, extensions)
    digest = _seq(_seq(_oid("2.16.840.1.101.3.4.2.1"), null), _der(0x04, hashlib.sha256(body).digest()))
    padded = b"\0\1" + b"\xff" * (256 - 3 - len(digest)) + b"\0" + digest
    signature = pow(int.from_bytes(padded, "big"), d, n).to_bytes(256, "big")
    pem = lambda label, der: f"-----BEGIN {label}-----\n" + base64.encodebytes(der).decode() + f"-----END {label}-----\n"
    return pem("CERTIFICATE", _seq(body, sha_rsa, _der(0x03, b"\0" + signature))), pem("RSA PRIVATE KEY", key)


def local_addresses():
    """IPv4 addresses of this PC, the one of the default route first."""
    found = []
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("192.0.2.1", 9))                  # no packet is sent: only picks the interface
            found.append(s.getsockname()[0])
    except OSError:
        pass
    try:
        found += [a[4][0] for a in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)]
    except OSError:
        pass
    return [a for a in dict.fromkeys(found) if not a.startswith(("127.", "169.254."))]


# ── server ───────────────────────────────────────────────────────────────────────────────────────
CODE_PAGE = b"""<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>LightHouse Studio</title>
<body style="background:#101216;color:#ddd;font:22px system-ui;text-align:center;padding-top:12vh"><h2>LightHouse Studio</h2>
<p>Code shown on the PC</p><form onsubmit="location.href='/'+document.getElementById('c').value.trim()+'/';return false">
<input id="c" inputmode="numeric" maxlength="6" autofocus style="font-size:40px;width:6em;text-align:center">
<button style="font-size:34px">OK</button></form>"""


class QuestServer:
    """state, fc, swarm: the bridge's sources of drone data. folder: where certificate and code are kept."""

    def __init__(self, state, fc, swarm, folder, control=None):
        self.state, self.fc, self.swarm, self.folder, self.control = state, fc, swarm, folder, control
        self.lock = threading.Lock()
        self.guess_lock = threading.Lock()
        self.server = None
        self.port = None
        self.code = None
        self.files = {}            # name -> (revision, bytes)
        self.scene, self.scene_rev = {}, 0
        self.headsets = {}         # client id -> last report
        self.error = None

    # ── for the PC (the editor, through the bridge's local API)
    def start(self):
        with self.lock:
            if self.server:
                return
            os.makedirs(self.folder, exist_ok=True)
            cert, key, code = (os.path.join(self.folder, n) for n in ("cert.pem", "key.pem", "code.txt"))
            if not (os.path.exists(cert) and os.path.exists(key)):
                certificate, private = make_certificate(local_addresses())
                with open(os.open(key, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), "w") as f:
                    f.write(private)
                with open(cert, "w") as f:
                    f.write(certificate)
            try:
                with open(code) as f:
                    self.code = f.read().strip()
            except OSError:
                self.code = ""
            if not (len(self.code) == 6 and self.code.isdigit()):
                self.code = f"{secrets.randbelow(10 ** 6):06d}"
                with open(code, "w") as f:
                    f.write(self.code)
            context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            context.load_cert_chain(cert, key)
            server = None
            for port in PORTS:
                try:
                    server = _Server(("0.0.0.0", port), self._handler())
                    break
                except OSError as error:
                    last = error
            if server is None:
                raise OSError(f"no free port in {PORTS[0]}-{PORTS[-1]}: {last}")
            # The handshake happens in each client's own thread: one silent client cannot block the others.
            server.socket = context.wrap_socket(server.socket, server_side=True, do_handshake_on_connect=False)
            self.server, self.port, self.headsets = server, port, {}
            threading.Thread(target=server.serve_forever, daemon=True).start()

    def stop(self):
        with self.lock:
            server, self.server = self.server, None
            self.headsets = {}
        if self.control:
            self.control.configure({"allowed": False})
        if server:
            server.shutdown()
            server.server_close()

    def status(self):
        now = time.monotonic()
        with self.lock:
            self.headsets = {k: h for k, h in self.headsets.items() if now - h["at"] < HEADSET_TIMEOUT_S}
            return {"running": self.server is not None, "port": self.port, "code": self.code,
                    "urls": [f"https://{a}:{self.port}/{self.code}" for a in local_addresses()] if self.server else [],
                    "files": {name: rev for name, (rev, _) in self.files.items()}, "scene_rev": self.scene_rev,
                    "control": self.control.status() if self.control else None,
                    "headsets": [{k: v for k, v in h.items() if k != "at"} for h in self.headsets.values()]}

    def put_file(self, name, revision, data):
        if name not in UPLOADS:
            raise ValueError("unknown file")
        with self.lock:
            self.files[name] = (revision, data)

    def set_scene(self, scene):
        if not isinstance(scene, dict):
            raise ValueError("scene must be an object")
        with self.lock:
            self.scene, self.scene_rev = scene, self.scene_rev + 1

    # ── for the headset
    def drones(self):
        with self.lock:
            fleet, server = self.scene.get("fleet"), self.scene.get("server")
        if fleet == "swarm":
            if not server:
                return []
            self.swarm.set_server(server)                # keeps the link alive even if the editor is minimised
            out = []
            for d in self.swarm.snapshot()["drones"]:
                p = d["pos"]
                if p:
                    out.append({"id": str(d["id"]), "p": [round(p[k], 4) for k in "xyz"], "yaw": p.get("yaw"), "age": p.get("age"),
                                "n": p.get("count"), "roll": d["roll"], "pitch": d["pitch"], "armed": d["armed"], "light": d["light"],
                                "mode": d.get("mode"), "battery": d.get("battery"), "ekf": d.get("ekf_ok"), "cmd": d.get("cmd"),
                                "override": d.get("override"), "volt": d.get("voltage"), "rx": self._rx(d),
                                "target": self.control.target_of(d["id"]) if self.control else None})
            return out
        p, age = self.state.latest()
        if p is None:
            return []
        hud = self.fc.snapshot() or {}
        return [{"id": "DRONE", "p": [round(p[k], 4) for k in "xyz"], "yaw": p.get("yaw"), "age": round(age, 2),
                 "n": self.state.snapshot()["sequence"], "roll": hud.get("roll"), "pitch": hud.get("pitch"),
                 "armed": hud.get("armed"), "light": None}]

    @staticmethod
    def _rx(drone):
        """Lighthouse reception for the drone's status page: per station how many sensors it reaches (a fresh ray
        in at least half of the last snapshots) and its angle pairs per second; per sensor the decoded share."""
        vis, rx = drone.get("vis"), drone.get("rx")
        if not vis and not rx:
            return None
        out = {"names": ["BS4", "BS10", "BS0", "BS1"]}
        if vis:
            n = vis["n_bs"]
            out["seen"] = [sum(1 for s in range(4) if vis["fresh"][s][b] >= 50) for b in range(n)]
            out["names"] = out["names"][:n]
        if rx:
            out["load"], out["pairs"] = rx["load"], rx["pairs"][:len(out["names"])]
            out["decoded"] = [round(100 * s["dec"] / s["cap"]) if s["cap"] else None for s in rx["sensors"]]
            out["lost"] = [s["lost"] for s in rx["sensors"]]
            out["cfg"] = all(s["cfg_ok"] for s in rx["sensors"])
        return out

    def command(self, client, data):
        """Flying from the headset (quest_control.py). "alive" is its sign of life."""
        if self.control is None:
            return {"error": "not available"}
        if data.get("op") == "alive":
            return {"holder": self.control.alive(client, data.get("me"))}
        try:
            return self.control.command(client, data)
        except Refused as error:
            return {"error": str(error)}

    def _report(self, client, data):
        clean = {"fps": data.get("fps"), "vr": bool(data.get("vr")), "note": str(data.get("note") or "")[:300]}
        with self.lock:
            old = self.headsets.get(client)
            if old is None and len(self.headsets) >= 8:
                return
            if clean["note"] and (old is None or old["note"] != clean["note"]):
                print(f"Quest: {clean['note']}", flush=True)
            self.headsets[client] = dict(clean, at=time.monotonic())

    def _handler(self):
        quest = self

        class Handler(BaseHTTPRequestHandler):
            timeout = 15

            def _send(self, body, kind, status=200):
                self.send_response(status)
                self.send_header("Content-Type", kind)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.end_headers()
                self.wfile.write(body)

            def _path(self):
                """Path after the code, or None (already answered)."""
                parts = self.path.split("?", 1)[0].lstrip("/").split("/", 1)
                if parts[0] == "":
                    self._send(CODE_PAGE, "text/html; charset=utf-8")
                    return None
                if not secrets.compare_digest(parts[0].encode(), (quest.code or "-").encode()):
                    if parts[0] == "favicon.ico":
                        self.send_error(404)
                        return None
                    with quest.guess_lock:               # one wrong code per second, for everybody
                        time.sleep(1.0)
                    self._send(CODE_PAGE, "text/html; charset=utf-8", 403)
                    return None
                if len(parts) == 1:                      # the page uses relative addresses
                    self.send_response(301)
                    self.send_header("Location", f"/{quest.code}/")
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return None
                return parts[1]

            def do_GET(self):
                path = self._path()
                if path is None:
                    return
                if path == "":
                    with open(os.path.join(_HERE, "quest_vr.html"), "rb") as f:
                        self._send(f.read(), "text/html; charset=utf-8")
                elif path in UPLOADS:
                    with quest.lock:
                        entry = quest.files.get(path)
                    if entry is None:
                        self.send_error(404)
                        return
                    self.connection.settimeout(60)
                    self._send(entry[1], UPLOADS[path])
                elif path == "live":
                    self._live()
                else:
                    self.send_error(404)

            def do_POST(self):
                path = self._path()
                if path is None:
                    return
                length = int(self.headers.get("Content-Length") or 0)
                if path not in ("report", "cmd") or not 0 < length < 4096:
                    self.send_error(404)
                    return
                try:
                    data = json.loads(self.rfile.read(length))
                    client = f"{self.client_address[0]}/{str(data.get('client') or data.get('id'))[:16]}"
                    if path == "cmd":
                        self._send(json.dumps(quest.command(client, data)).encode(), "application/json")
                        return
                    quest._report(client, data)
                except (ValueError, TypeError, AttributeError):
                    self.send_error(400)
                    return
                self._send(b"{}", "application/json")

            def _live(self):
                """Server-sent events: the scene when it changes, the drones RATE_HZ times a second."""
                self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                sent_scene, last, last_at, sent_control = None, None, 0.0, None
                running = quest.server
                while quest.server is running and running is not None:
                    with quest.lock:
                        key = (quest.scene_rev, tuple((n, r) for n, (r, _) in sorted(quest.files.items())))
                        scene = dict(quest.scene, room_rev=(quest.files.get("room.bin") or (None,))[0])
                    out = b""
                    if key != sent_scene:
                        sent_scene = key
                        out += b"event: scene\ndata: " + json.dumps(scene).encode() + b"\n\n"
                    control = json.dumps(quest.control.public() if quest.control else {"allowed": False}).encode()
                    if control != sent_control:
                        sent_control = control
                        out += b"event: control\ndata: " + control + b"\n\n"
                    drones = json.dumps(quest.drones()).encode()
                    if drones != last or time.monotonic() - last_at > 1.0:   # at least once a second: the link is alive
                        last, last_at = drones, time.monotonic()
                        out += b"event: drones\ndata: " + drones + b"\n\n"
                    if out:
                        self.wfile.write(out)
                    time.sleep(1.0 / RATE_HZ)

            def log_message(self, _format, *_args):
                pass

        return Handler


class _Server(ThreadingHTTPServer):
    daemon_threads = True
    # Windows: SO_REUSEADDR would let two programs share the port.
    allow_reuse_address = os.name != "nt"

    def handle_error(self, request, client_address):
        pass                                             # refused certificates, headsets that go to sleep
