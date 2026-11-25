/**
 * @file   angle_decoder.c
 * @brief  LH2 angle decoder — LFSR counts → azimuth + elevation (EMA filtered)
 *
 * Direct C port of utils/angle_lib/angle_decoder.py.
 *
 * Polynomial → basestation index mapping (see NUM_BS in angle_decoder.h):
 *   poly 8  or 9  → bs index 0  (physical base station 4)
 *   poly 20 or 21 → bs index 1  (physical base station 10)
 *   poly 0  or 1  → bs index 2  (physical base station 0)
 *   poly 2  or 3  → bs index 3  (physical base station 1)
 *   anything else → skip
 */

#include "angle_decoder.h"

#define _USE_MATH_DEFINES  /* MSVC */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "pico/time.h"
#include "../ootx/ootx.h"

#define LFSR_LOG_INTERVAL_US 250000ULL

static uint64_t s_last_lfsr_log_us[NUM_SENSORS][LH2_BASESTATION_COUNT][LH2_SWEEP_COUNT];
static bool     s_ootx_stream = false;
static uint32_t s_pairs[NUM_BS];  ///< angle pairs decoded per station (decoder health, STAT line)
static uint32_t s_unpaired[NUM_BS];  ///< sweeps dropped: the other sweep was from an older turn

// ---------------------------------------------------------------------------
// Private helpers
// ---------------------------------------------------------------------------

/** Physical base station (polynomial pair = poly / 2) → base-station index, or -1. */
static const int8_t _PHYSICAL_TO_INDEX[LH2_BASESTATION_COUNT] = {
    [0] = 2, [1] = 3, [2] = -1, [3] = -1, [4] = 0, [5] = -1, [6] = -1, [7] = -1,
    [8] = -1, [9] = -1, [10] = 1, [11] = -1, [12] = -1, [13] = -1, [14] = -1, [15] = -1,
};

/** Convert a polynomial number to a basestation index (see NUM_BS), or -1. */
static inline int _poly_to_bs(uint8_t poly) {
    return (poly >> 1) < LH2_BASESTATION_COUNT ? _PHYSICAL_TO_INDEX[poly >> 1] : -1;
}

/**
 * @brief  Measured beam angle of one light plane for the ideal ray (1, y, z).
 *
 * Base-station factory model (OOTX calibration data, as used by the Crazyflie):
 * the plane is tilted by (nominal - tilt), offset by phase, and wobbles by
 * gibmag * cos(azimuth + gibphase). Curve / ogee terms are not used.
 */
static float _distorted_beam(float y, float z, float nominal_tilt, const lh2_plane_cal_t *p)
{
    float azimuth = atanf(y);
    float s = z * tanf(nominal_tilt - p->tilt) / sqrtf(1.0f + y * y);
    s = fminf(1.0f, fmaxf(-1.0f, s));
    return azimuth + asinf(s) - p->phase + p->gibmag * cosf(azimuth + p->gibphase);
}

/**
 * @brief  Remove the factory distortion from both beam angles [rad], in place.
 *
 * The model maps ideal to measured angles, so it is inverted by fixed-point
 * iteration starting from the measured angles (converges in 2-3 steps).
 */
static void _apply_factory_cal(const lh2_cal_t *cal, float *beam0, float *beam1)
{
    const float measured0 = *beam0, measured1 = *beam1;
    float ideal0 = measured0, ideal1 = measured1;
    for (int i = 0; i < 5; i++) {
        float y = tanf(0.5f * (ideal0 + ideal1));
        float z = sinf(ideal1 - ideal0) / (TAN_30 * (cosf(ideal0) + cosf(ideal1)));
        float error0 = measured0 - _distorted_beam(y, z, -(float)M_PI / 6.0f, &cal->plane[0]);
        float error1 = measured1 - _distorted_beam(y, z, (float)M_PI / 6.0f, &cal->plane[1]);
        ideal0 += error0;
        ideal1 += error1;
        if (fabsf(error0) < 1e-6f && fabsf(error1) < 1e-6f) break;
    }
    *beam0 = ideal0;
    *beam1 = ideal1;
}

/**
 * @brief  Attempt to compute azimuth + elevation from two accumulated sweeps.
 *
 * Called whenever both has_sweep[0] and has_sweep[1] are true.
 * Updates ema_az, ema_el, valid, last_update_us and resets has_sweep.
 */
static void _finalize_angles(lh2_angles_t *slot,
                             const lh2_cal_t *cal,
                             uint64_t now_us)
{
    float a0 = slot->raw_sweep[0];
    float a1 = slot->raw_sweep[1];

    /* The same beam twice (see SAME_BEAM_MARGIN_DEG): no angle in it. */
    if (fabsf(fabsf(a0 - a1) - 120.0f) < SAME_BEAM_MARGIN_DEG) {
        slot->has_sweep[0] = false;
        slot->has_sweep[1] = false;
        return;
    }

    /* Swap guard: if |a0 - a1| > 120° the two sweeps were interchanged.
     * db_lh2's sweep slot is whichever slot was free first, not which laser
     * plane hit, so re-apply each plane's own calibration to the swapped
     * counts. Correcting only the B offset (diff = 2*(B0 - B1) - diff) leaves
     * an (A0 - A1) * lfsr error of ~1° horizontal / 6-10° vertical.
     * Real pairs have |a0 - a1| = 2*asin(tan(el)*tan 30°) <= 111° up to the 55° edge of the field
     * of view, swapped ones 240° minus that (>= 129°): 120° splits them (90° swapped real pairs
     * above 51° elevation, e.g. near the ceiling with stations looking down).
     */
    if (fabsf(a0 - a1) > 120.0f) {
        a0 = cal->A0 * (float)slot->raw_lfsr[1] + cal->B0;
        a1 = cal->A1 * (float)slot->raw_lfsr[0] + cal->B1;
    }

    /* Base-station factory calibration (lh2_factory_cal.h), on the plane angles. */
    float beam0 = a0 * ((float)M_PI / 180.0f);
    float beam1 = a1 * ((float)M_PI / 180.0f);
    _apply_factory_cal(cal, &beam0, &beam1);
    a0 = beam0 * (180.0f / (float)M_PI);
    a1 = beam1 * (180.0f / (float)M_PI);

    float az_raw = (a0 + a1) * 0.5f;
    float diff   = a0 - a1;

    float diff_rad = (diff * 0.5f) * ((float)M_PI / 180.0f);
    float az_rad   = az_raw              * ((float)M_PI / 180.0f);

    /* elevation = atan( tan(diff/2) / TAN_30 / cos(az) )  [Python reference] */
    float y_proj  = tanf(diff_rad) / TAN_30 / cosf(az_rad);
    float el_raw  = atanf(y_proj) * (180.0f / (float)M_PI);

    /* Bitcraze (horiz, vert) reconstruction [radians] for the calibrated-pose solver.
     * Uses the swap-corrected sweep angles (s0c, s1c) derived from az_raw + diff,
     * matching LighthouseBsVector.from_lh2():
     *   horiz = (s0 + s1) / 2
     *   vert  = atan2( sin(s1 - s0), tan(30°) * (cos s0 + cos s1) )
     */
    float s0c_rad = (az_raw + diff * 0.5f) * ((float)M_PI / 180.0f);  /* sweep 0 */
    float s1c_rad = (az_raw - diff * 0.5f) * ((float)M_PI / 180.0f);  /* sweep 1 */
    float horiz_rad = az_rad;
    float vert_rad  = atan2f(sinf(s1c_rad - s0c_rad),
                             TAN_30 * (cosf(s0c_rad) + cosf(s1c_rad)));

    if (!(fabsf(horiz_rad) < FOV_LIMIT_RAD && fabsf(vert_rad) < FOV_LIMIT_RAD)) {
        slot->has_sweep[0] = false;
        slot->has_sweep[1] = false;
        return;
    }

    /* Alpha-beta update on the capture times: predict, gate a lone outlier, correct. */
    const uint64_t meas_us = slot->sweep_us[0] > slot->sweep_us[1] ? slot->sweep_us[0] : slot->sweep_us[1];
    bool restart = !slot->valid || now_us - slot->last_update_us > EMA_RESET_US;
    if (!restart && meas_us <= slot->meas_us) {   /* a late pair (sweeps arrive out of order): older news */
        slot->has_sweep[0] = false;
        slot->has_sweep[1] = false;
        return;
    }
    if (restart) {
        /* Nothing recent to compare with: wait for a second pair that agrees. */
        const uint64_t age = meas_us >= slot->seen_us ? meas_us - slot->seen_us : 0;
        const float    tol = ANGLE_GATE_RAD + CONFIRM_RATE * (float)age * 1e-6f;
        const bool     ok  = slot->seen_us != 0 && age <= CONFIRM_US
                          && fabsf(horiz_rad - slot->seen_horiz) <= tol && fabsf(vert_rad - slot->seen_vert) <= tol;
        slot->seen_horiz = horiz_rad;
        slot->seen_vert  = vert_rad;
        slot->seen_us    = meas_us;
        if (!ok) {
            slot->has_sweep[0] = false;
            slot->has_sweep[1] = false;
            return;
        }
    }
    const float dt = restart ? 0.0f : (float)(meas_us - slot->meas_us) * 1e-6f;
    const float pred_h = slot->ema_horiz + slot->rate_horiz * dt;
    const float pred_v = slot->ema_vert  + slot->rate_vert  * dt;
    const float res_h = horiz_rad - pred_h, res_v = vert_rad - pred_v;
    if (!restart && (fabsf(res_h) > ANGLE_GATE_RAD || fabsf(res_v) > ANGLE_GATE_RAD)) {
        if (++slot->gated < ANGLE_GATE_N) {
            slot->has_sweep[0] = false;
            slot->has_sweep[1] = false;
            return;                       /* filter and last_update_us untouched */
        }
        restart = true;                   /* it keeps disagreeing: real motion */
    }
    slot->gated = 0;
    if (restart) {
        slot->ema_az     = az_raw;
        slot->ema_el     = el_raw;
        slot->ema_horiz  = horiz_rad;
        slot->ema_vert   = vert_rad;
        slot->rate_horiz = 0.0f;
        slot->rate_vert  = 0.0f;
    } else {
        slot->ema_az    = EMA_ALPHA * az_raw + (1.0f - EMA_ALPHA) * slot->ema_az;   /* legacy prints */
        slot->ema_el    = EMA_ALPHA * el_raw + (1.0f - EMA_ALPHA) * slot->ema_el;
        slot->ema_horiz = pred_h + AB_ALPHA * res_h;
        slot->ema_vert  = pred_v + AB_ALPHA * res_v;
        slot->rate_horiz = fmaxf(-AB_MAX_RATE, fminf(AB_MAX_RATE, slot->rate_horiz + AB_BETA * res_h / dt));
        slot->rate_vert  = fmaxf(-AB_MAX_RATE, fminf(AB_MAX_RATE, slot->rate_vert  + AB_BETA * res_v / dt));
    }

    slot->raw_horiz      = horiz_rad;
    slot->raw_vert       = vert_rad;
    slot->seen_horiz     = horiz_rad;
    slot->seen_vert      = vert_rad;
    slot->seen_us        = meas_us;
    slot->valid          = true;
    slot->meas_us        = meas_us;
    slot->last_update_us = now_us;
    slot->has_sweep[0]   = false;
    slot->has_sweep[1]   = false;
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

void angle_decoder_init(lh2_angles_t out[NUM_SENSORS][NUM_BS],
                        const lh2_cal_t cal[NUM_BS])
{
    (void)cal;  /* not used at init time — kept in signature for symmetry */
    memset(out, 0, sizeof(lh2_angles_t) * NUM_SENSORS * NUM_BS);
    for (int s = 0; s < NUM_SENSORS; s++) {
        for (int b = 0; b < NUM_BS; b++) {
            out[s][b].raw_sweep[0] = 0.0f;
            out[s][b].raw_sweep[1] = 0.0f;
            out[s][b].raw_lfsr[0]  = 0u;
            out[s][b].raw_lfsr[1]  = 0u;
            out[s][b].has_sweep[0] = false;
            out[s][b].has_sweep[1] = false;
            out[s][b].ema_az       = 0.0f;
            out[s][b].ema_el       = 0.0f;
            out[s][b].ema_horiz    = 0.0f;
            out[s][b].ema_vert     = 0.0f;
            out[s][b].raw_horiz    = 0.0f;
            out[s][b].raw_vert     = 0.0f;
            out[s][b].valid        = false;
            out[s][b].last_update_us = 0;
        }
    }
}

void angle_decoder_update(db_lh2_t        lh2[NUM_SENSORS],
                          lh2_angles_t    out[NUM_SENSORS][NUM_BS],
                          const lh2_cal_t cal[NUM_BS],
                          uint64_t        now_us)
{
    for (int s = 0; s < NUM_SENSORS; s++) {
        for (int sweep = 0; sweep < LH2_SWEEP_COUNT; sweep++) {
            for (int slot = 0; slot < LH2_BASESTATION_COUNT; slot++) {
                /* Only consume slots db_lh2_process_location() has decoded */
                if (lh2[s].data_ready[sweep][slot] != DB_LH2_PROCESSED_DATA_AVAILABLE) {
                    continue;
                }

                uint8_t  poly = lh2[s].locations[sweep][slot].selected_polynomial;
                uint32_t lfsr = lh2[s].locations[sweep][slot].lfsr_location;
                int bs_idx    = _poly_to_bs(poly);
                uint8_t physical_bs = poly >> 1;

                /* Mark slot consumed regardless of whether we use the data */
                lh2[s].data_ready[sweep][slot] = DB_LH2_NO_NEW_DATA;

                if ((physical_bs == 0 || physical_bs == 1) &&
                    (s_last_lfsr_log_us[s][slot][sweep] == 0 ||
                     now_us - s_last_lfsr_log_us[s][slot][sweep] >= LFSR_LOG_INTERVAL_US)) {
                    printf("L,%d,%u,%d,%u,%lu,%llu\n", s, physical_bs, sweep, poly,
                           (unsigned long)lfsr, (unsigned long long)now_us);
                    s_last_lfsr_log_us[s][slot][sweep] = now_us;
                }

                if (bs_idx < 0) {
                    continue;  /* unknown polynomial — skip */
                }

                uint64_t capture_us = to_us_since_boot(lh2[s].timestamps[sweep][slot]);
                ootx_add_hit(bs_idx, poly, lfsr, capture_us);  /* factory calibration, decoded on board */
                if (s_ootx_stream) {
                    printf("O,%d,%d,%u,%lu,%llu\n", s, bs_idx, poly, (unsigned long)lfsr,
                           (unsigned long long)capture_us);
                }

                const lh2_cal_t *c = &cal[bs_idx];
                lh2_angles_t    *ang = &out[s][bs_idx];

                /* Convert LFSR count to sweep angle */
                float raw_angle;
                if (sweep == 0) {
                    raw_angle = c->A0 * (float)lfsr + c->B0;
                } else {
                    raw_angle = c->A1 * (float)lfsr + c->B1;
                }

                /* The other sweep waiting for this one is from an older turn: not its pair. */
                const int other = 1 - sweep;
                if (ang->has_sweep[other]) {
                    uint64_t gap = capture_us > ang->sweep_us[other] ? capture_us - ang->sweep_us[other]
                                                                     : ang->sweep_us[other] - capture_us;
                    if (gap > PAIR_MAX_GAP_US) {
                        ang->has_sweep[other] = false;
                        s_unpaired[bs_idx]++;
                    }
                }

                ang->raw_sweep[sweep] = raw_angle;
                ang->raw_lfsr[sweep]  = lfsr;
                ang->sweep_us[sweep]  = capture_us;
                ang->has_sweep[sweep] = true;

                /* If both sweeps are now in, compute az/el */
                if (ang->has_sweep[0] && ang->has_sweep[1]) {
                    _finalize_angles(ang, c, now_us);
                    s_pairs[bs_idx]++;
                }
            }
        }
    }
}

void angle_decoder_set_ootx_stream(bool enabled)
{
    s_ootx_stream = enabled;
}

bool angle_decoder_bs_fresh(const lh2_angles_t out[NUM_SENSORS][NUM_BS],
                            int s, int b, uint64_t now_us)
{
    if (s < 0 || s >= NUM_SENSORS || b < 0 || b >= NUM_BS) return false;
    const lh2_angles_t *a = &out[s][b];
    return a->valid && (now_us - a->last_update_us) <= FRESHNESS_US;
}

bool angle_decoder_is_fresh(const lh2_angles_t out[NUM_SENSORS][NUM_BS],
                            int s,
                            uint64_t now_us)
{
    /* With more than two stations a sensor rarely sees all of them: any two are enough. */
    int fresh = 0;
    for (int b = 0; b < NUM_BS; b++) {
        if (angle_decoder_bs_fresh(out, s, b, now_us)) fresh++;
    }
    return fresh >= MIN_BS_FOR_POINT;
}

uint32_t angle_decoder_pairs(int bs)
{
    return (bs >= 0 && bs < NUM_BS) ? s_pairs[bs] : 0u;
}

uint32_t angle_decoder_unpaired(int bs)
{
    return (bs >= 0 && bs < NUM_BS) ? s_unpaired[bs] : 0u;
}

int angle_decoder_physical(int bs)
{
    for (int p = 0; p < LH2_BASESTATION_COUNT; p++)
        if (_PHYSICAL_TO_INDEX[p] == bs) return p;
    return -1;
}

uint32_t angle_decoder_poly_mask(void)
{
    uint32_t mask = 0;
    for (int physical = 0; physical < LH2_BASESTATION_COUNT; physical++) {
        if (_PHYSICAL_TO_INDEX[physical] >= 0) {
            mask |= 3u << (2 * physical);   /* both polynomials of the station */
        }
    }
    return mask;
}
