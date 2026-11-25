#!/usr/bin/env python3
"""Show over Wi-Fi (no USB cable) what the Pico receives, and where the signal stops.

    python rx_stats_udp.py            (stop with Ctrl-C; also saved to rx_stats_<time>.txt)

Close LightHouse Studio / Mission Planner / the bundle first (they use UDP 14550) and join the drone's Wi-Fi.
Every 3 s: which MAVLink systems are heard (1/1 = flight controller, 1/191 = Pico) and, from the
Pico's TUNNEL snapshots (any firmware), how many of the 4 sensors each station is seen by.
With firmware since feat/rx-fast-fail also its counters ("RX" lines), per sensor in one second: cap = light pulses
captured, dec = decoded, bad = not decoded, short = decoded from short pulses, lost = core 1 too slow,
light = mean length of the light pulses (decoded / not decoded), cfg = TS4231 configuration.
Every lighthouse position (ODOMETRY) goes to rx_stats_<time>_odom.csv (room axes: x toward the 1 m
mark, y left, z up, for a firmware with heading 0) and every raw-angle snapshot to ..._angles.csv.
"""
import argparse
import math
import os
import socket
import statistics
import struct
import time
from collections import Counter

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

PICO_COMPID = 191
TUNNEL_TYPE_LH2 = 0x4C48
NAMES = ("BS4", "BS10", "BS0", "BS1")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--connect", default="udpin:0.0.0.0:14550")
    parser.add_argument("--heartbeat-to", default="192.168.4.1:14555", help="Wi-Fi radio ('' = none)")
    args = parser.parse_args()
    name = time.strftime("rx_stats_%Y%m%d_%H%M%S.txt")
    base = name[:-4]
    with open(name, "w", encoding="utf-8") as out, open(base + "_odom.csv", "w", encoding="utf-8") as odom, \
            open(base + "_angles.csv", "w", encoding="utf-8") as angles:
        odom.write("pc_time,usec,x,y,z,yaw_deg\n")
        angles.write("pc_time,usec,sensor,station,horiz_rad,vert_rad,age_ms\n")
        track = []
        def say(text: str) -> None:
            line = time.strftime("%H:%M:%S ") + text
            print(line, flush=True)
            out.write(line + "\n")
            out.flush()

        say(f"saved to {os.path.abspath(name)}")
        try:
            say("this PC's addresses: " + ", ".join(socket.gethostbyname_ex(socket.gethostname())[2])
                + "   (drone Wi-Fi = 192.168.4.x)")
        except OSError:
            pass
        try:
            link = mavutil.mavlink_connection(args.connect, source_system=255, source_component=190)
        except OSError as error:
            say(f"CANNOT OPEN {args.connect}: {error} - another program is using the port, close it")
            return
        links = [link]
        if args.heartbeat_to:
            links.append(mavutil.mavlink_connection(f"udpout:{args.heartbeat_to}",
                                                    source_system=255, source_component=190))
        heard, types, snapshots, seen, last = Counter(), Counter(), 0, Counter(), time.monotonic()
        last_beat = 0.0
        try:
            while True:
                now = time.monotonic()
                if now - last_beat >= 1.0:
                    last_beat = now
                    for target in links:
                        try:
                            target.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                                      mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0,
                                                      mavutil.mavlink.MAV_STATE_ACTIVE)
                        except OSError:
                            pass  # Wi-Fi not connected yet
                message = link.recv_match(blocking=True, timeout=0.2)
                if message is not None:
                    kind = message.get_type()
                    heard[f"{message.get_srcSystem()}/{message.get_srcComponent()}"] += 1
                    types[kind] += 1
                    if kind == "STATUSTEXT":
                        who = "" if message.get_srcComponent() == PICO_COMPID else "[FC] "
                        say(who + message.text.rstrip("\x00"))
                    elif kind == "ODOMETRY" and message.get_srcComponent() == PICO_COMPID:
                        w, qx, qy, qz = message.q
                        yaw = -math.degrees(math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
                        track.append((message.x, -message.y, -message.z, yaw))
                        odom.write(f"{time.time():.3f},{message.time_usec},{message.x:.4f},{-message.y:.4f},"
                                   f"{-message.z:.4f},{yaw:.2f}\n")
                    elif kind == "TUNNEL" and message.payload_type == TUNNEL_TYPE_LH2:
                        data = bytes(message.payload[:message.payload_length])
                        if len(data) >= 95 and data[:3] == b"LH\x03":
                            usec, mask = struct.unpack_from("<QH", data, 5)
                            values, ages = struct.unpack_from("<32h", data, 15), struct.unpack_from("<16B", data, 79)
                            for index in range(16):
                                if mask >> index & 1:
                                    angles.write(f"{time.time():.3f},{usec},{index // 4},{NAMES[index % 4]},"
                                                 f"{values[2 * index] / 16384:.6f},{values[2 * index + 1] / 16384:.6f},"
                                                 f"{ages[index]}\n")
                            snapshots += 1
                            for index in range(16):
                                seen[index] += mask >> index & 1
                        elif len(data) >= 76 and data[:2] == b"LR" and data[2] in (1, 2):
                            pairs = struct.unpack_from("<4H", data, 4)
                            say(f"RX core1 {data[3]}%  pairs/s " + "  ".join(f"{NAMES[b]} {pairs[b]}" for b in range(4)))
                            if data[2] == 2 and len(data) >= 92:
                                st = struct.unpack_from("<8H", data, 76)
                                say("   sweeps/s (of 400) and light: " + "  ".join(
                                    f"{NAMES[b]} {st[2 * b]} {st[2 * b + 1] / 10:.1f} us" for b in range(4)))
                            for s in range(4):
                                cap, dec, bad, short, lost, cfg, us_ok, us_bad = struct.unpack_from("<8H", data, 12 + 16 * s)
                                say(f"   S{s} cap {cap} dec {dec} bad {bad} short {short} lost {lost}  light: decoded "
                                    f"{us_ok / 10:.1f} us, bad {us_bad / 10:.1f} us  cfg {'ok' if cfg == 0x392B else hex(cfg)}")
                if now - last >= 3.0:
                    last = now
                    if not heard:
                        say("heard NOTHING - not on the drone's Wi-Fi, or the radio / drone is off")
                    else:
                        say("heard " + ", ".join(f"{k} x{v}" for k, v in sorted(heard.items())))
                        if snapshots:
                            # the Pico sends 10 snapshots/s, only when at least one sensor sees something
                            say(f"  TUNNEL {snapshots} of ~30 snapshots; times each sensor saw each station:")
                            for s in range(4):
                                say(f"    S{s}: " + "  ".join(f"{NAMES[b]} {seen[s * 4 + b]:2d}" for b in range(4)))
                        else:
                            say("  no TUNNEL from the Pico - types: " + ", ".join(sorted(types)))
                    if len(track) >= 3:
                        columns = list(zip(*track))
                        say(f"  POSITION {len(track)} (90 expected): " + "  ".join(
                            f"{axis} {statistics.median(c):+.2f} m (sd {100 * statistics.pstdev(c):.1f} cm, "
                            f"range {100 * (max(c) - min(c)):.0f} cm)" for axis, c in zip("xyz", columns)))
                    else:
                        say("  no POSITION from the Pico")
                    odom.flush(), angles.flush()
                    track = []
                    heard, types, snapshots, seen = Counter(), Counter(), 0, Counter()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
