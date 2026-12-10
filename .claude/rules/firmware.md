# Firmware Rules (`rp2350_firmware/src/`)

## Build

```bash
# Both targets
make -C rp2350_firmware/src/build crossing_beams crossing_beams_synthetic -j$(nproc)
```

The build directory is pre-configured — never re-run `cmake`. Uses `make`, not `ninja`.

After any source change, rebuild and commit the affected UF2(s) alongside the source. Both UF2s are tracked in git.

## Source layout

```
rp2350_firmware/src/
  main.c               — dual-core entry point (real + synthetic via #ifdef)
  bs_poses_cal.h       — GENERATED: base-station poses, do not hand-edit
  lh2/                 — PIO+DMA TS4231 capture + LFSR decoder (core 1 only)
  angle_decoder/       — LFSR counts → EMA-filtered (horiz, vert) angles
  solve3d/             — triangulation (fundamental matrix)
  mavlink/             — hand-rolled MAVLink v2: ODOMETRY TX, EKF/TIMESYNC RX
  build/               — artifacts (UF2s committed here)
```

## Dual-core constraint

All `db_lh2_init()` calls must run on **core 1** — they arm PIO IRQs on the executing core. Never call them from core 0 / `main()`.

`g_capture_ready` gates core 0's loop; `g_home_set` signals EKF health to core 1 (synthetic restarts square walk on rising edge).

## MAVLink ODOMETRY (msg #331)

- **frame_id = 20** (`MAV_FRAME_LOCAL_FRD`), **child_frame_id = 12** (`MAV_FRAME_BODY_FRD`). ArduPilot's `handle_odometry()` silently discards anything else — LOCAL_NED (1/8) does **not** work.
- World frame is right-handed z-up (X → 1 m mark, Y left); `LOCAL_FRD` is X forward, Y right, Z down → negate **y and z** on send: `mavlink_send_odometry(..., last_cx, -last_cy, -last_cz)`. Negating z alone mirrors the lateral axis (position hold drifts away sideways). The bridge negates both back for the UI. With compass yaw ArduPilot treats these positions as north/east, so `main.c` then turns them by `BS_WORLD_HEADING_DEG` (compass heading of world +X, written into `bs_poses_cal.h` by `calibrate_export.py --heading-deg`; missing = 0). A wrong heading makes position hold circle the spot (toilet bowl). The bridge reads the same define and undoes it.
- ODOMETRY is sent at **30 Hz** (`ODOM_INTERVAL_US`), outside the 10 Hz block (`PRINT_INTERVAL_US`: TUNNEL, OOTX, USB prints), and only with a position newer than the last one sent whose stamp is ≥ `ODOM_MIN_GAP_US` (25 ms) later — EKF3 drops ExtNav samples stamped < 20 ms apart (`extNavIntervalMin_ms`, so ≤ 50 Hz; yaw from the quaternion is limited to 20 Hz by `sensorIntervalMin_ms`).
- UART to the FC at **921600 baud** (`MAV_BAUD`; set `SERIALx_BAUD = 921` on the Pico port). RX is interrupt-driven into a 1 KB ring (`mavlink_rx_update()` parses it), so bytes are not lost while the loop is busy; `STAT` reports `rx_lost` (should stay 0). At 115200 one 10 Hz burst (ODOMETRY 245 B + TUNNEL 145 B) took ~34 ms and blocked core 0; at 921600 ~4 ms.
- **Yaw from the four sensors** (branch `feat/extnav-yaw`): `_board_yaw()` in `main.c` fits the board layout `BOARD_XY` (wand_sensors.json, Y flipped: seen from above, component side up) to the triangulated sensors (2D least squares, ≥ 3 sensors) and adds `BOARD_NOSE_DEG` (where the nose points on the board; 180 = from S1 toward S0, from the 2026-10-21 flight log). ODOMETRY carries it as a yaw-only quaternion (clockwise about down, + the +X heading, like the position) with its variance in `pose_covariance[15/18/20]` (0.12 rad² ≈ 20° with 4 sensors — measured flight noise on the 4 cm board; 2.0 when older than 0.5 s). ArduPilot uses it with `EK3_SRC1_YAW = 6` (ExtNav) — no compass indoors. USB prints `YAW,<deg world CCW from +X>,<fresh>` at 10 Hz; the bridge/UI show it (0 = nose toward the 1 m mark). ODOMETRY is not sent before the first yaw.
- **Angle filter**: the solver's angles (`ema_horiz/ema_vert`) come from an alpha-beta filter (angle + rate, `AB_ALPHA` 0.30 / `AB_BETA` 0.05) run on the sweeps' capture times; a pair farther than `ANGLE_GATE_RAD` (1.5°) from the *prediction* is left out (`ANGLE_GATE_N` = 3 in a row restart it), late pairs (out of order) are skipped. The solver (`solve3d_calib_run`) uses only rays captured ≤ `SOLVE3D_RAY_MAX_AGE_US` (100 ms) ago and carries each one to the solve time with the filter's rate, so all rays describe the same moment and ODOMETRY `time_usec` is that solve time (log 2026-10-26: with rays up to `FRESHNESS_US` = 500 ms old, 23 % of the rays used were > 100 ms old, the old stamp — the mean capture time of all fresh rays — jumped, ODOMETRY came out at ~15 Hz instead of 30 and the measured Lc rose to 86 ms). ODOMETRY goes out only when new sweeps were decoded since the last one (`angle_decoder_pairs`). Simulated vs the old EMA 0.2 + 3° gate: lag 120–140 → ~30 ms. Synthetic capture now stamps its sweeps. Measured on the drone (back-and-forth test, IMU vs lighthouse velocity, 2026-10-22): total lag motion → arrival at the FC 357 → ~135 ms, frozen positions 16–28 % → < 1 %.
- **ArduPilot ExtNav parameters (measured 2026-10-22)**: `VISO_DELAY_MS = 60` (the EKF then tracks the real drone within ~5 ms; 80 overshoots by ~30 ms and doubles the innovations — ArduPilot does use the capture-time stamp), `VISO_POS_M_NSE = 0.1` (0.5 let the EKF drift 16 cm rms from the lighthouse position in PosHold; 0.1 → 3.7 cm), `VISO_YAW_M_NSE = 0.35`, `EK3_SRC1_YAW = 6`.
- **Outlier filtering** (flight log 2026-10-21: one wrong ray in ~13 % of snapshots, isolated ODOMETRY spikes up to metres): `angle_decoder.c` leaves a pair farther than `ANGLE_GATE_RAD` (3°) from its EMA out of the EMA (`ANGLE_GATE_N` = 3 in a row = real motion, restart) and restarts the EMA after `EMA_RESET_US` (100 ms) without data. `main.c` drops sensors farther than `BOARD_MAX_SPREAD_M` (8 cm) from the median of the others (`_board_check`) and believes a centre jump > `JUMP_GATE_M` (30 cm) only after `JUMP_PERSIST_US` (200 ms). Replayed on that flight: spikes > 10 cm 80 → 5, sensor yaw noise 25° → 13°.
- ODOMETRY `time_usec` is in the **Pico's own clock** (not TIMESYNC-corrected): ArduPilot's `JitterCorrection` learns the offset (max lag 500 ms, re-converges every 100 samples). A TIMESYNC lock mid-flight would step the stamps back ~6 s (Pico boots before the FC) and ArduPilot would treat ~100 samples as 500 ms old. TUNNEL still uses `mavlink_timesync_corrected_us()`. Before 2026-10-25 the UART RX was polled with a 32-byte FIFO and TIMESYNC never locked in flight (log 2026-10-23: steady +6 s offset, lag 55–70 ms) — RX is now interrupt-driven.

## Sweep reception (lh2/, branch `feat/lh2-rx-quality`)

- **Demodulation**: `_demodulate_light` fits one half-bit grid (32/12 = 2.67 samples) to all the edges of a capture (phase per rising / falling edge) and puts each edge in its slot, so a late edge is a 1-2 bit error, not a slip of every following bit. When no polynomial matches, the original run-length demodulator (`_demodulate_light_runs`) is tried with the original exact search. Define `LH2_DEMOD_RUNS` to go back to the original path only.
- **Polynomial search** (`_determine_polynomial`): seed offsets from 8 on, longest prefix of confirmed bits with errors allowed by length (`_bit_error_threshold`: < 24 bits exact, 24+ 1, 30+ 2, 36+ 4), only the polynomials of our stations (`db_lh2_set_polynomial_mask(angle_decoder_poly_mask())`). The 17-bit seed is always exact: tolerated errors never move the LFSR position. Host test on synthetic captures (jitter, glitches, short pulses): decoded 18 → 54 % at 0.6-sample edge jitter, wrong positions 0.85 → 0.4 %, same absolute LFSR position as the original.
- `LH2_MOCAP_FILTER` is off (only for rooms with a Qualisys mocap). The dynamic LFSR checkpoints are stored masked to 17 bits (they never matched before: ~14x faster search). The ring buffer is read with interrupts off (the capture IRQ shares core 1).
- **Pairing** (`angle_decoder.c`): the two sweeps of a pair must be ≤ `PAIR_MAX_GAP_US` (20 ms) apart, else the older is dropped (`unpaired` in STAT). Swap guard at |a0 − a1| > 120° (real pairs ≤ 111° up to the 55° field-of-view edge, swapped ≥ 129°).
- **Short pulses and decoder speed** (branch `feat/rx-fast-fail`, 2026-11-25, stations at 4.45 m: on the floor the light pulses last ~5.5 µs, the decoding needed 44 bits = 7.3 µs, and core 1 was at 99 % and lost 46 % of the captures). `crossing_beams` runs from RAM (`copy_to_ram`: from flash the same decoder stayed at 99 %). `_determine_polynomial` checks the recurrence of a whole word at once (`_recurrence_residual`) and fully checks only seeds whose first `POLY_QUICK_CHECK` (4) bits are right; LFSR positions come from a hash of one state every 64 (`db_lh2_build_lfsr_tables`, at boot on core 1, 128 KB, at most 8 polynomials), identical to `_lfsr_index_search` (checked on all 131071 states of one polynomial and 1 in 7 of the others). The slow fallback demodulator only runs on captures ≥ `FALLBACK_MIN_SPAN`. `_determine_polynomial_short` takes exact matches of ≥ 10 bits after the seed inside the light (28 bits = 4.7 µs); noise passes it in ~5 % of captures, so a short match counts only if the same station was within `SHORT_WINDOW` counts of a recent position (`_near_last`, per sensor, two sweeps share the polynomials). Measured on the floor: core 1 ~65 %, 0 % lost, 30 positions/s between BS0-BS1 and between BS4-BS10.
- **Pair checks** (`angle_decoder.c`): a pair with |a0 − a1| within 9° of 120° is the same beam twice (dropped); angles over 69° are dropped; after a gap (`EMA_RESET_US`) a pair counts only if it agrees with the last pair seen ≤ `CONFIRM_US` (0.6 s) ago, so a station seen less often than that is ignored. `main.c` puts the board centre right with the last yaw when fewer than 4 sensors are valid.
- **TUNNEL `LR` v2** each second (`mavlink_send_lh2_rx`): core 1 load, pairs/s, per-sensor counters, mean light length, per-station decoded sweeps. `utils/user_interface/rx_stats_udp.py` shows and logs them over Wi-Fi (no USB). Pico STATUSTEXT and GPS_INPUT did not reach the PC in a 2026-11-25 test: do not use them for diagnostics.
- **USB `RX` line** each second, per sensor: `captured/decoded/fixed/nopoly/lfsr/lost` and the TS4231 configuration read back at boot (`cfg,S0=ok` = 0x392B). Far from a station: captures arriving but not decoded = decoder; no captures = light / sensor.

## Skybrush SHOW mode without a GPS (branch `feat/skybrush-gps-time`)

Skybrush's ArduCopter fork (CMCopter-4.6 / 4.7) only arms for the show if `AP::gps().time_week() > 0` (`is_prepared_to_take_off()`), even with `SHOW_SYNC_MODE = 0` (countdown on the drone's own clock). With `SKYBRUSH_GPS_TIME` (main.c, default 1) the Pico sends `GPS_INPUT` at 5 Hz with no fix (`fix_type = 1`, everything ignored, made-up week 2400 + uptime) and `SET_GPS_GLOBAL_ORIGIN` (45.0 / 9.0 / 100 m, the bridge's `FAKE_ORIGIN`) every 5 s until 30 s after the EKF is healthy. `GPS_INPUT` is used only with `GPS_TYPE = 14` on the flight controller; the EKF ignores a no-fix GPS. In Live: environment **Outdoor**, origin 45.0 / 9.0, orientation = `BS_WORLD_HEADING_DEG`, AHL (the Server uploads a MAVLink show only with a geodetic coordinate system; the show frame has Y left of X like the room).

## System id (several drones)

The Pico learns the flight controller's `SYSID_THISMAV` from its HEARTBEAT (compid 1, reaches every port whatever the `SRx_` rates) or EKF_STATUS_REPORT (`s_fc_sysid` in `mavlink/mavlink.c`; 1 until heard). It uses it as its own sysid (the GCS bridge keeps only the vehicle's sysid) and as `target_system` of SET_GPS_GLOBAL_ORIGIN and COMMAND_LONG: ArduPilot ignores messages addressed to another system, so with the old fixed target 1 a second drone with `SYSID_THISMAV = 2` never got its EKF origin (no geographic position, 2026-12-10).

## TIMESYNC

We do **not** send outgoing TIMESYNC requests. The offset EMA is seeded from the FC's own broadcasts (incoming `tc1=0` frames). See `_dispatch_timesync()` in `mavlink/mavlink.c`.

## EKF health

`EKF_NEED_FLAGS = 0x0001 | 0x0008` (ATTITUDE | POS_HORIZ_REL). `g_home_set` latches true once healthy; `DO_SET_HOME` is sent exactly once.

## Angle conversion (main.c + angle_decoder.c)

`CAL_BS*_A0/B0/A1/B1` follow the period model: `A = 360 * 8 / period` (period from DotBots `LH_PERIODS`, mode 5 = 947000 for BS0, mode 11 = 919000 for BS1), `B0 = -120`, `B1 = -240`. They are physics, not fitted — do not replace them with fitted values (the old `history_calibration.txt` fits distorted large angles; see `utils/calibration/calib_runs/RESULTS.md`).

Each station's imperfections are removed afterwards with its factory calibration (phase, tilt, gibbous per plane) from `lh2_factory_cal.h`, which is GENERATED by `utils/calibration/lh2_ootx.py --header` — never hand-edit it; regenerate it when a base station is replaced. The synthetic build uses zero factory calibration.

The header is only the power-up default: like the Crazyflie, the drone also decodes each station's OOTX by itself (`ootx/ootx.c`, fed by `angle_decoder.c` with every sweep: bit = polynomial parity, turn start = capture time − lfsr/6 MHz, turns voted in a small window because sweeps reach core 0 out of order). Frames repeat back to back every 443 turns, so each turn is voted into slot (turn mod 443) of a ring: turns without sweeps (common with 4 stations) fill in on later repetitions — simulated with 85 % of turns missing it still decodes. `main.c` applies a newly decoded frame to `CAL[]` at run time (`OOTX,<name>,uid=...,applied` line) and sends every station's state every 0.5 s round-robin as a TUNNEL `"LO"` v2 message (`mavlink_send_lh2_ootx`: bs, flags bit0 valid, frames_ok, bits, missed, coverage %, payload_len, payload ≤ 43 B; the bridge also reads v1). The GCS (Calib → Factory calibration) shows it and saves it to `lh2_factory_calibration.json` + `lh2_factory_cal.h` without a USB cable.

## Base stations (up to 4)

`NUM_BS = 4` (angle_decoder.h). Index → physical station: 0 = BS4 (poly 8/9, period 947000), 1 = BS10 (poly 20/21, 919000), 2 = BS0 (poly 0/1, 959000), 3 = BS1 (poly 2/3, 957000). BS4/BS10 keep 0/1 so older calibrations and sessions stay valid.

- `bs_poses_cal.h` (generated) uses designated initializers; stations not calibrated yet stay all-zero and `bs_pose_valid()` makes the solver ignore them. `lh2_factory_cal.h` (generated) may lack a station: `main.c` then applies no factory correction for it.
- A sensor is triangulated when ≥ `MIN_BS_FOR_POINT` (2) calibrated stations see it: least-squares closest point to all their rays (`solve3d.c`); with 3+ rays one farther than `SOLVE3D_OUTLIER_M` is dropped.
- MAVLink TUNNEL is format **v3** (95 bytes): int16 angles in 1/16384 rad, u8 ages, 16-bit valid mask, index = sensor × NUM_BS + bs. `capture_lh2.py` parses v2 and v3.
- USB prints `STAT,pairs/s,BS4=..,BS10=..,BS0=..,BS1=..` every second: decoded angle pairs per station (≈ 50 per sensor per station at full rate).

## Synthetic mode

`crossing_beams_synthetic` builds `main.c` with `-DSYNTHETIC_CAPTURE`. Core 1 fabricates LFSR counts, for every calibrated station, for a 1×1 m square at z=2 m. Sensor offsets are a 5×5 cm square (`SYN_SENSOR_OFF`). No lh2/ layer is compiled in.
