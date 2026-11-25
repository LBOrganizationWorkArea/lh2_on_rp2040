/**
 * @file   angle_decoder.h
 * @brief  LH2 angle decoder — LFSR counts → azimuth + elevation (EMA filtered)
 *
 * C port of utils/angle_lib/angle_decoder.py.
 * Sits on top of the lh2 hardware layer: reads db_lh2_t.locations,
 * converts LFSR counts to sweep angles using linear calibration coefficients,
 * reconstructs azimuth + elevation, and applies an EMA filter.
 *
 * Dependency: lh2/lh2.h  (db_lh2_t type only — no other crossing_beams headers)
 */

#ifndef ANGLE_DECODER_H
#define ANGLE_DECODER_H

#include <stdbool.h>
#include <stdint.h>
#include "../lh2/lh2.h"

// ---------------------------------------------------------------------------
// Compile-time constants
// ---------------------------------------------------------------------------
#define NUM_SENSORS 4   ///< Number of TS4231 photodiode sensors
/// Number of base stations. Index → physical station (channel = polynomial pair / 2):
///   0 = BS4 (poly 8/9), 1 = BS10 (poly 20/21), 2 = BS0 (poly 0/1), 3 = BS1 (poly 2/3).
/// BS4 / BS10 keep indices 0 / 1 so existing calibrations and recorded sessions stay valid.
#define NUM_BS      4
#define MIN_BS_FOR_POINT 2   ///< stations that must see a sensor to triangulate it

#define EMA_ALPHA   0.2f         ///< EMA smoothing factor (α in paper)
/* The solver's angles (ema_horiz / ema_vert) come from an alpha-beta filter: angle + angular
 * rate, so a moving drone is followed without the lag of a plain EMA (which made the position
 * ~80-160 ms late and, with the gate below, froze it during fast moves: log 2026-10-22).
 * A pair farther than ANGLE_GATE_RAD from the *predicted* angle is a mis-decoded sweep (flight
 * log 2026-10-21: one wrong ray in ~13 % of snapshots) and is left out; ANGLE_GATE_N in a row
 * are real motion and restart the filter. After EMA_RESET_US without data it restarts too. */
/* Gains and gate from a simulation of hover / 0.5 m/s passes / the 4 g shake test with 30 % lost
 * and late pairs and 4 % bad sweeps: vs the old EMA 0.2 + 3 deg gate, lag 120-140 -> ~30 ms and
 * angle error 2-3x lower. Real angle noise is far below the gate (still drone: p99 0.01 deg). */
#define AB_ALPHA        0.30f    ///< angle correction gain
#define AB_BETA         0.05f    ///< rate correction gain (~ alpha^2 / (2 - alpha))
#define AB_MAX_RATE     10.0f    ///< [rad/s] clamp
#define ANGLE_GATE_RAD  0.026f   ///< 1.5 deg from the prediction (the motion is predicted, so it can be tight)
#define ANGLE_GATE_N    3
#define EMA_RESET_US    100000ULL
#define TAN_30      0.57735027f  ///< tan(30°) — used in elevation reconstruction
/** The two sweeps of a pair must be at most this far apart: the same or the next half of a rotor
 * turn (periods 18.5-20 ms). An older one (its beam was lost for a while) is dropped, not paired. */
#define PAIR_MAX_GAP_US 20000ULL
/**
 * Same beam in both slots: |a0 - a1| is 120 deg (the offset between the planes), never a real pair
 * (<= 111 deg up to the 55 deg edge of the field of view) nor a swapped one (>= 129 deg). Seen when
 * a station is received now and then (log 2026-11-25: angles off by up to 90 deg, always the same).
 */
#define SAME_BEAM_MARGIN_DEG 9.0f
#define FOV_LIMIT_RAD        1.2f    ///< no real angle is farther than this (69 deg)
/**
 * After a gap (EMA_RESET_US) a pair is believed only if it agrees with the last pair seen, not
 * older than CONFIRM_US, within ANGLE_GATE_RAD plus CONFIRM_RATE per second: a lone wrong pair
 * (wrong sweep, reflection) of a barely received station has no partner.
 */
#define CONFIRM_US   600000ULL
#define CONFIRM_RATE 0.26f           ///< [rad/s] (15 deg/s: 1 m/s at 4 m)
#define FRESHNESS_US 500000ULL   ///< Maximum age before an angle is considered stale [µs]

// ---------------------------------------------------------------------------
// Types
// ---------------------------------------------------------------------------

/**
 * @brief  Linear calibration coefficients for one base station.
 *
 *   sweep 0 angle [deg] = A0 * lfsr + B0
 *   sweep 1 angle [deg] = A1 * lfsr + B1
 */
typedef struct {
    float phase;     ///< plane offset error [rad]
    float tilt;      ///< plane tilt error vs the nominal ±30° [rad]
    float gibmag;    ///< gibbous (azimuth wobble) magnitude [rad]
    float gibphase;  ///< gibbous phase [rad]
} lh2_plane_cal_t;

typedef struct {
    float A0, B0;   ///< sweep-0 coefficients
    float A1, B1;   ///< sweep-1 coefficients
    lh2_plane_cal_t plane[2];  ///< base-station factory calibration of plane 0 / 1 (all zero: none)
} lh2_cal_t;

/**
 * @brief  Decoded + EMA-filtered angles for one (sensor × basestation) pair.
 */
typedef struct {
    float    raw_sweep[2];       ///< pending raw angle per sweep [deg]; NAN until received
    uint32_t raw_lfsr[2];        ///< LFSR count behind raw_sweep (re-calibrated if the slots are swapped)
    bool     has_sweep[2];       ///< true once the corresponding raw_sweep is valid
    float    ema_az;             ///< EMA-smoothed azimuth   [degrees] (legacy solve3d path)
    float    ema_el;             ///< EMA-smoothed elevation [degrees] (legacy solve3d path)
    float    ema_horiz;          ///< filtered Bitcraze horizontal angle [radians] (solver; alpha-beta)
    float    ema_vert;           ///< filtered Bitcraze vertical   angle [radians] (solver; alpha-beta)
    float    rate_horiz;         ///< its angular rate [rad/s]
    float    rate_vert;          ///< [rad/s]
    uint64_t sweep_us[2];        ///< capture time of each pending sweep [us since boot]
    float    seen_horiz;         ///< last plausible pair, taken or not: a restart must agree with it
    float    seen_vert;
    uint64_t seen_us;            ///< capture time of that pair (0: none)
    uint64_t meas_us;            ///< capture time of the last pair taken into the filter
    float    raw_horiz;          ///< Instantaneous horizontal angle [radians]
    float    raw_vert;           ///< Instantaneous vertical angle [radians]
    bool     valid;              ///< true once at least one complete pair has been decoded
    uint8_t  gated;              ///< consecutive pairs left out of the EMA (ANGLE_GATE_RAD)
    uint64_t last_update_us;     ///< timestamp of last successful decode [µs since boot]
} lh2_angles_t;

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/**
 * @brief  Initialise the angle state table and load calibration.
 *
 * Must be called once before the first angle_decoder_update().
 *
 * @param out  [NUM_SENSORS][NUM_BS] table to initialise
 * @param cal  calibration coefficients for each basestation
 */
void angle_decoder_init(lh2_angles_t out[NUM_SENSORS][NUM_BS],
                        const lh2_cal_t cal[NUM_BS]);

/**
 * @brief  Scan all data_ready slots, decode new LFSR counts, update EMA angles.
 *
 * Call every loop iteration, immediately after db_lh2_process_location().
 * Clears data_ready flags for every slot it consumes.
 *
 * @param lh2    array of NUM_SENSORS lh2 instances
 * @param out    angle state table (updated in place)
 * @param cal    calibration coefficients
 * @param now_us current time in microseconds since boot
 */
void angle_decoder_update(db_lh2_t        lh2[NUM_SENSORS],
                          lh2_angles_t    out[NUM_SENSORS][NUM_BS],
                          const lh2_cal_t cal[NUM_BS],
                          uint64_t        now_us);

/**
 * @brief  Enable/disable the OOTX bit stream on USB stdio.
 *
 * When enabled, every decoded sweep prints
 *   O,<sensor>,<bs index>,<polynomial>,<lfsr>,<capture time us>
 * The polynomial's parity is the base station's OOTX ("slow") bit for that
 * rotor turn; utils/calibration/lh2_ootx.py decodes the factory calibration
 * from it. Off by default (it is ~800 lines/s).
 */
void angle_decoder_set_ootx_stream(bool enabled);

/**
 * @brief  True if base station @p b has a fresh angle pair for sensor @p s.
 */
bool angle_decoder_bs_fresh(const lh2_angles_t out[NUM_SENSORS][NUM_BS],
                            int s, int b, uint64_t now_us);

/**
 * @brief  True if at least MIN_BS_FOR_POINT base stations have fresh angles for sensor @p s.
 *
 * @param out    angle state table
 * @param s      sensor index [0, NUM_SENSORS)
 * @param now_us current time in microseconds since boot
 */
bool angle_decoder_is_fresh(const lh2_angles_t out[NUM_SENSORS][NUM_BS],
                            int s,
                            uint64_t now_us);

/**
 * @brief  Angle pairs decoded per base station since boot (all sensors), for the
 *         decoder health line printed by main (STAT,...).
 */
uint32_t angle_decoder_pairs(int bs);

/**
 * @brief  Sweeps of base station @p bs dropped since boot because the other sweep of the pair
 *         was older than PAIR_MAX_GAP_US (one of the two beams is not received).
 */
uint32_t angle_decoder_unpaired(int bs);

/**
 * @brief  Bit mask of the polynomials of the stations in use (bit n = polynomial n), for
 *         db_lh2_set_polynomial_mask().
 */
uint32_t angle_decoder_poly_mask(void);

/** Physical station (polynomial / 2) of a station index, or -1. */
int angle_decoder_physical(int bs);

#endif /* ANGLE_DECODER_H */
