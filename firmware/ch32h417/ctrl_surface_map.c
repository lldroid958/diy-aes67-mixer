/*
 * ctrl_surface_map.c - GAP-13 / ECO-002 control-surface metadata bridge.
 * Pure portable C99; see ctrl_surface_map.h. Zero dynamic allocation.
 *
 * Build (host test):
 *   gcc -std=c99 -Wall -Wextra -Werror -O2 \
 *     firmware/ch32h417/fpga_ctrl_spi.c firmware/ch32h417/ctrl_surface_map.c \
 *     firmware/ch32h417/test_ctrl_surface_map.c -o build/test_ctrl_surface_map -lm
 */
#include "ctrl_surface_map.h"
#include "fpga_ctrl_spi.h"

#include <math.h>
#include <string.h>

/* ------------------------------------------------------------------ */
/* Enum value/label tables (order == params/control_metadata.yaml).    */
/* ------------------------------------------------------------------ */
static const csm_enum_t csm_en_in_pad = {2, {"pad_out", "pad_in"}, {"PAD OUT", "PAD -20"}};
static const csm_enum_t csm_en_in_phantom = {2, {"off", "on"}, {"48V OFF", "48V ON"}};
static const csm_enum_t csm_en_in_input_select = {2, {"front_xlr", "rear_db25_xfmr"}, {"Front XLR", "Rear XFMR"}};
static const csm_enum_t csm_en_in_mode = {4, {"mic", "mic_48v", "mic_pad", "line"}, {"Mic", "Mic+48V", "Mic+Pad", "Line"}};
static const csm_enum_t csm_en_eq_type = {5, {"bell", "low_shelf", "high_shelf", "hpf", "lpf"}, {"Bell", "Lo Shelf", "Hi Shelf", "HPF", "LPF"}};
static const csm_enum_t csm_en_comp_detector = {2, {"peak", "rms"}, {"Peak", "RMS"}};
static const csm_enum_t csm_en_route_send_tap = {2, {"pre_dsp", "post_dsp"}, {"Pre", "Post"}};

const csm_enum_t csm_afe_sequence = {7, {"mute_fade", "phantom_off_latch", "discharge_wait", "relay_latch", "relay_settle", "gain_apply", "fade_up"}, {"FADING", "48V OFF", "DISCHARGING", "SWITCHING", "SETTLING", "GAIN", "UNMUTE"}};

/* comp.ratio stepped list (== compressor.yaml parameter_ranges.ratio walk). */
static const double csm_steps_comp_ratio[10] = {1.0, 1.5, 2.0, 3.0, 4.0, 6.0, 8.0, 10.0, 20.0, 64.0};

/* id_policy.scopes counts (index_base 1) and eq_band_plan band_count, by code. */
static const uint8_t csm_scope_counts[7] = {0, 32, 32, 1, 8, 16, 2};
static const uint8_t csm_eq_band_counts[7] = {0, 5, 4, 4, 4, 0, 0};

/* ------------------------------------------------------------------ */
/* Parameter template table (25 rows). One line per row for the sync   */
/* tool. Field order: id, num_id, type, curve, scopes, flags, min, max,*/
/* step, def, det_oct, det_dec, steps, steps_count, en. NAN = null.    */
/* ------------------------------------------------------------------ */
static const csm_param_t csm_params[] = {
    {"in.preamp_gain_db", 0x0101u, CSM_T_NUMBER, CSM_CURVE_LINEAR, CSM_SC_CHANNEL_STRIP, CSM_F_PROVISIONAL, -8.0, 34.0, 3.0, 1.0, 0, 0, NULL, 0, NULL},
    {"in.digital_trim_db", 0x0102u, CSM_T_NUMBER, CSM_CURVE_LINEAR, CSM_SC_CHANNEL_STRIP, CSM_F_UNCONTRACTED, NAN, NAN, 0.1, NAN, 0, 0, NULL, 0, NULL},
    {"in.pad", 0x0103u, CSM_T_ENUM, CSM_CURVE_NONE, CSM_SC_CHANNEL_STRIP, 0, NAN, NAN, NAN, 0.0, 0, 0, NULL, 0, &csm_en_in_pad},
    {"in.phantom_48v", 0x0104u, CSM_T_ENUM, CSM_CURVE_NONE, CSM_SC_CHANNEL_STRIP, 0, NAN, NAN, NAN, 0.0, 0, 0, NULL, 0, &csm_en_in_phantom},
    {"in.input_select", 0x0105u, CSM_T_ENUM, CSM_CURVE_NONE, CSM_SC_CHANNEL_STRIP, CSM_F_CH1_4, NAN, NAN, NAN, 0.0, 0, 0, NULL, 0, &csm_en_in_input_select},
    {"in.mode", 0x0106u, CSM_T_ENUM, CSM_CURVE_NONE, CSM_SC_CHANNEL_STRIP, 0, NAN, NAN, NAN, 0.0, 0, 0, NULL, 0, &csm_en_in_mode},
    {"eq.band{band}.type", 0x0201u, CSM_T_ENUM, CSM_CURVE_NONE, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX, 0, NAN, NAN, NAN, 0.0, 0, 0, NULL, 0, &csm_en_eq_type},
    {"eq.band{band}.f0_hz", 0x0202u, CSM_T_NUMBER, CSM_CURVE_LOG, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX, 0, 20.0, 20000.0, NAN, 1000.0, 12, 0, NULL, 0, NULL},
    {"eq.band{band}.gain_db", 0x0203u, CSM_T_NUMBER, CSM_CURVE_LINEAR, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX, 0, -18.0, 18.0, 0.5, 0.0, 0, 0, NULL, 0, NULL},
    {"eq.band{band}.q", 0x0204u, CSM_T_NUMBER, CSM_CURVE_LOG, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX, 0, 0.1, 10.0, NAN, 0.7071, 0, 24, NULL, 0, NULL},
    {"eq.bypass", 0x0205u, CSM_T_BOOL, CSM_CURVE_NONE, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX, 0, NAN, NAN, NAN, 0.0, 0, 0, NULL, 0, NULL},
    {"comp.threshold_db", 0x0301u, CSM_T_NUMBER, CSM_CURVE_LINEAR, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX, 0, -60.0, 0.0, 0.5, 0.0, 0, 0, NULL, 0, NULL},
    {"comp.ratio", 0x0302u, CSM_T_NUMBER, CSM_CURVE_STEPPED, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX, 0, 1.0, 64.0, NAN, 2.0, 0, 0, csm_steps_comp_ratio, 10, NULL},
    {"comp.knee_db", 0x0303u, CSM_T_NUMBER, CSM_CURVE_LINEAR, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX, 0, 0.0, 24.0, 1.0, 0.0, 0, 0, NULL, 0, NULL},
    {"comp.attack_ms", 0x0304u, CSM_T_NUMBER, CSM_CURVE_LOG, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX, 0, 0.1, 100.0, NAN, 10.0, 0, 24, NULL, 0, NULL},
    {"comp.release_ms", 0x0305u, CSM_T_NUMBER, CSM_CURVE_LOG, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX, 0, 1.0, 2000.0, NAN, 100.0, 0, 24, NULL, 0, NULL},
    {"comp.makeup_db", 0x0306u, CSM_T_NUMBER, CSM_CURVE_LINEAR, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX, 0, 0.0, 24.0, 0.5, 0.0, 0, 0, NULL, 0, NULL},
    {"comp.rms_ms", 0x0307u, CSM_T_NUMBER, CSM_CURVE_LOG, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX, 0, 1.0, 100.0, NAN, 10.0, 0, 24, NULL, 0, NULL},
    {"comp.detector_mode", 0x0308u, CSM_T_ENUM, CSM_CURVE_NONE, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX, 0, NAN, NAN, NAN, 0.0, 0, 0, NULL, 0, &csm_en_comp_detector},
    {"comp.bypass", 0x0309u, CSM_T_BOOL, CSM_CURVE_NONE, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX, 0, NAN, NAN, NAN, 0.0, 0, 0, NULL, 0, NULL},
    {"delay.manual_samples", 0x0401u, CSM_T_NUMBER, CSM_CURVE_LINEAR, CSM_SC_CHANNEL_STRIP, 0, 0.0, 1024.0, 1.0, 0.0, 0, 0, NULL, 0, NULL},
    {"route.src_id", 0x0501u, CSM_T_ROUTING, CSM_CURVE_NONE, CSM_SC_CHANNEL_STRIP, 0, NAN, NAN, NAN, NAN, 0, 0, NULL, 0, NULL},
    {"route.dst_id", 0x0502u, CSM_T_ROUTING, CSM_CURVE_NONE, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX|CSM_SC_OUTPUT, 0, NAN, NAN, NAN, NAN, 0, 0, NULL, 0, NULL},
    {"route.crosspoint_gain_db", 0x0503u, CSM_T_NUMBER, CSM_CURVE_LINEAR, CSM_SC_CHANNEL_STRIP|CSM_SC_MIX_BUS|CSM_SC_MAIN|CSM_SC_MATRIX|CSM_SC_OUTPUT, CSM_F_MUTE_MIN|CSM_F_Q230, NAN, 6.0, 0.5, 0.0, 0, 0, NULL, 0, NULL},
    {"route.send_tap", 0x0504u, CSM_T_ENUM, CSM_CURVE_NONE, CSM_SC_CHANNEL_STRIP, 0, NAN, NAN, NAN, 1.0, 0, 0, NULL, 0, &csm_en_route_send_tap}
};

/* ------------------------------------------------------------------ */
/* Lookup                                                              */
/* ------------------------------------------------------------------ */
const csm_param_t *csm_table(void) { return csm_params; }

size_t csm_count(void) { return sizeof(csm_params) / sizeof(csm_params[0]); }

const csm_param_t *csm_find_id(const char *id)
{
    size_t i;
    if (id == NULL) {
        return NULL;
    }
    for (i = 0u; i < csm_count(); i++) {
        if (strcmp(csm_params[i].id, id) == 0) {
            return &csm_params[i];
        }
    }
    return NULL;
}

const csm_param_t *csm_find_num(uint16_t num_id)
{
    size_t i;
    if (num_id == 0u) {
        return NULL;   /* 0x0000 reserved (id_policy.numeric_id_reserved) */
    }
    for (i = 0u; i < csm_count(); i++) {
        if (csm_params[i].num_id == num_id) {
            return &csm_params[i];
        }
    }
    return NULL;
}

unsigned csm_scope_count(unsigned scope_code)
{
    if (scope_code < 1u || scope_code > 6u) {
        return 0u;
    }
    return (unsigned)csm_scope_counts[scope_code];
}

unsigned csm_eq_band_count(unsigned scope_code)
{
    if (scope_code < 1u || scope_code > 6u) {
        return 0u;
    }
    return (unsigned)csm_eq_band_counts[scope_code];
}

/* ------------------------------------------------------------------ */
/* Instance validation                                                 */
/* ------------------------------------------------------------------ */
csm_status_t csm_instance_ok(const csm_param_t *p, unsigned scope,
                             unsigned index, unsigned band)
{
    unsigned cnt, bc;
    if (p == NULL) {
        return CSM_ERR_NULL;
    }
    if (scope < 1u || scope > 6u) {
        return CSM_ERR_ARG;
    }
    if ((p->scopes & (1u << scope)) == 0u) {
        return CSM_ERR_ARG;
    }
    cnt = csm_scope_count(scope);
    if (index < 1u || index > cnt) {
        return CSM_ERR_ARG;
    }
    if ((p->flags & CSM_F_CH1_4) != 0u && index > 4u) {
        return CSM_ERR_ARG;
    }
    if (strstr(p->id, "{band}") != NULL) {
        bc = csm_eq_band_count(scope);
        if (band < 1u || band > bc) {
            return CSM_ERR_ARG;
        }
    } else if (band != 0u) {
        return CSM_ERR_ARG;
    }
    return CSM_OK;
}

/* ------------------------------------------------------------------ */
/* Quantization                                                        */
/* ------------------------------------------------------------------ */
/* ASSUMPTION: stepped tie resolves to the higher list entry. */
static double nearest_step(const csm_param_t *p, double v)
{
    uint8_t i;
    double lo, hi;
    if (v <= p->steps[0]) {
        return p->steps[0];
    }
    if (v >= p->steps[p->steps_count - 1u]) {
        return p->steps[p->steps_count - 1u];
    }
    for (i = 1u; i < p->steps_count; i++) {
        if (p->steps[i] >= v) {
            hi = p->steps[i];
            lo = p->steps[i - 1u];
            return (v - lo < hi - v) ? lo : hi;
        }
    }
    return p->steps[p->steps_count - 1u];
}

csm_status_t csm_quantize(const csm_param_t *p, double in, double *out)
{
    double v, anchor, k, n;
    int mute;
    if (p == NULL || out == NULL) {
        return CSM_ERR_NULL;
    }
    if (p->type != CSM_T_NUMBER) {
        return CSM_ERR_TYPE;
    }
    if ((p->flags & CSM_F_UNCONTRACTED) != 0u) {
        return CSM_ERR_UNCONTRACTED;   /* never invent a GAP-06 range */
    }
    if (isnan(in)) {
        return CSM_ERR_ARG;
    }
    mute = (p->flags & CSM_F_MUTE_MIN) != 0u;
    if (isinf(in)) {
        if (in < 0.0) {
            if (mute) {
                *out = -INFINITY;      /* explicit mute request */
                return CSM_OK;
            }
            v = p->min;
        } else {
            v = p->max;
        }
    } else {
        v = in;
    }
    if (!mute && v < p->min) {
        v = p->min;
    }
    if (v > p->max) {
        v = p->max;
    }
    if (p->curve == CSM_CURVE_LINEAR) {
        /* anchor 0 for mute, else min (check_control_metadata._check_param).
         * floor(k+0.5) == round-to-nearest, ties toward +inf (crossbar
         * contract numerics.rounding_mode). */
        anchor = mute ? 0.0 : p->min;
        k = (v - anchor) / p->step;
        n = floor(k + 0.5);
        v = anchor + n * p->step;
        if (v > p->max) {
            v = p->max;
        }
        if (!mute && v < p->min) {
            v = p->min;
        }
    } else if (p->curve == CSM_CURVE_STEPPED) {
        v = nearest_step(p, v);
    }
    /* LOG: clamp only. detents_per_octave/decade are UI metadata, not a
     * value grid (YAML step is null for log curves). */
    *out = v;
    return CSM_OK;
}

/* ------------------------------------------------------------------ */
/* Value word encoding                                                 */
/* ------------------------------------------------------------------ */
csm_status_t csm_value_word(const csm_param_t *p, double qval, uint32_t *word)
{
    double g, w;
    int32_t s;
    if (p == NULL || word == NULL) {
        return CSM_ERR_NULL;
    }
    if (p->type == CSM_T_NUMBER) {
        if ((p->flags & CSM_F_Q230) != 0u) {
            if (isinf(qval) && qval < 0.0) {
                *word = 0u;            /* mute == exact gain word 0 */
                return CSM_OK;
            }
            if (isnan(qval) || isinf(qval)) {
                return CSM_ERR_ARG;
            }
            g = pow(10.0, qval / 20.0);
            w = floor(g * 1073741824.0 + 0.5);   /* 2^30, ties +inf */
            /* ASSUMPTION: a finite request never aliases the mute word 0;
             * floor at gain word 1. Upper clamp = contract Q2.30 max. */
            if (w < 1.0) {
                w = 1.0;
            }
            if (w > 2147483647.0) {
                w = 2147483647.0;
            }
            *word = (uint32_t)(int32_t)w;
            return CSM_OK;
        }
        if (isnan(qval) || isinf(qval)) {
            return CSM_ERR_ARG;
        }
        w = floor(qval * CSM_VALUE_SCALE + 0.5);
        if (w > 2147483647.0 || w < -2147483648.0) {
            return CSM_ERR_ARG;
        }
        s = (int32_t)w;
        *word = (uint32_t)s;
        return CSM_OK;
    }
    if (p->type == CSM_T_ENUM) {
        /* ASSUMPTION: enum ordinal = position in the YAML values list. */
        if (qval < 0.0 || qval >= (double)p->en->count || floor(qval) != qval) {
            return CSM_ERR_ARG;
        }
        *word = (uint32_t)qval;
        return CSM_OK;
    }
    if (p->type == CSM_T_BOOL) {
        if (qval != 0.0 && qval != 1.0) {
            return CSM_ERR_ARG;
        }
        *word = (uint32_t)qval;
        return CSM_OK;
    }
    return CSM_ERR_TYPE;
}

csm_status_t csm_enum_ordinal(const csm_param_t *p, const char *value,
                              unsigned *ord)
{
    uint8_t i;
    if (p == NULL || value == NULL || ord == NULL) {
        return CSM_ERR_NULL;
    }
    if (p->type != CSM_T_ENUM || p->en == NULL) {
        return CSM_ERR_TYPE;
    }
    for (i = 0u; i < p->en->count; i++) {
        if (strcmp(p->en->values[i], value) == 0) {
            *ord = (unsigned)i;
            return CSM_OK;
        }
    }
    return CSM_ERR_ARG;
}

const char *csm_enum_label(const csm_param_t *p, unsigned ord)
{
    if (p == NULL || p->type != CSM_T_ENUM || p->en == NULL) {
        return NULL;
    }
    if (ord >= (unsigned)p->en->count) {
        return NULL;
    }
    return p->en->labels[ord];
}

csm_status_t csm_default_word(const csm_param_t *p, uint32_t *word)
{
    double q;
    csm_status_t st;
    if (p == NULL || word == NULL) {
        return CSM_ERR_NULL;
    }
    if (p->type == CSM_T_NUMBER) {
        if ((p->flags & CSM_F_UNCONTRACTED) != 0u) {
            return CSM_ERR_UNCONTRACTED;
        }
        st = csm_quantize(p, p->def, &q);
        if (st != CSM_OK) {
            return st;
        }
        return csm_value_word(p, q, word);
    }
    if (p->type == CSM_T_ENUM || p->type == CSM_T_BOOL) {
        *word = (uint32_t)p->def;
        return CSM_OK;
    }
    return CSM_ERR_TYPE;   /* routing_id / action have null default */
}

/* ------------------------------------------------------------------ */
/* Descriptor + value encoders                                         */
/* ------------------------------------------------------------------ */
static uint32_t pack_w0(const csm_param_t *p, unsigned scope, unsigned index,
                        unsigned band)
{
    return ((uint32_t)p->num_id << CSM_W0_NUM_SHIFT) |
           ((uint32_t)scope << CSM_W0_SCOPE_SHIFT) |
           ((uint32_t)index << CSM_W0_INDEX_SHIFT) |
           ((uint32_t)band << CSM_W0_BAND_SHIFT) |
           (uint32_t)p->type;
}

csm_status_t csm_encode_number(const csm_param_t *p, unsigned scope,
                               unsigned index, unsigned band, double request,
                               uint32_t words[2], double *applied)
{
    csm_status_t st;
    double q;
    if (p == NULL || words == NULL) {
        return CSM_ERR_NULL;
    }
    st = csm_instance_ok(p, scope, index, band);
    if (st != CSM_OK) {
        return st;
    }
    if (p->type != CSM_T_NUMBER) {
        return CSM_ERR_TYPE;
    }
    st = csm_quantize(p, request, &q);
    if (st != CSM_OK) {
        return st;
    }
    st = csm_value_word(p, q, &words[1]);
    if (st != CSM_OK) {
        return st;
    }
    words[0] = pack_w0(p, scope, index, band);
    if (applied != NULL) {
        *applied = q;
    }
    return CSM_OK;
}

csm_status_t csm_encode_enum(const csm_param_t *p, unsigned scope,
                             unsigned index, unsigned band, const char *value,
                             uint32_t words[2])
{
    csm_status_t st;
    unsigned ord;
    if (p == NULL || words == NULL) {
        return CSM_ERR_NULL;
    }
    st = csm_instance_ok(p, scope, index, band);
    if (st != CSM_OK) {
        return st;
    }
    st = csm_enum_ordinal(p, value, &ord);
    if (st != CSM_OK) {
        return st;
    }
    words[0] = pack_w0(p, scope, index, band);
    words[1] = (uint32_t)ord;
    return CSM_OK;
}

csm_status_t csm_encode_bool(const csm_param_t *p, unsigned scope,
                             unsigned index, unsigned band, int value,
                             uint32_t words[2])
{
    csm_status_t st;
    if (p == NULL || words == NULL) {
        return CSM_ERR_NULL;
    }
    st = csm_instance_ok(p, scope, index, band);
    if (st != CSM_OK) {
        return st;
    }
    if (p->type != CSM_T_BOOL) {
        return CSM_ERR_TYPE;
    }
    words[0] = pack_w0(p, scope, index, band);
    words[1] = (value != 0) ? 1u : 0u;
    return CSM_OK;
}

csm_status_t csm_encode_routing(const csm_param_t *p, unsigned scope,
                                unsigned index, uint32_t raw_word,
                                uint32_t words[2])
{
    csm_status_t st;
    if (p == NULL || words == NULL) {
        return CSM_ERR_NULL;
    }
    st = csm_instance_ok(p, scope, index, 0u);
    if (st != CSM_OK) {
        return st;
    }
    if (p->type != CSM_T_ROUTING) {
        return CSM_ERR_TYPE;
    }
    words[0] = pack_w0(p, scope, index, 0u);
    /* ASSUMPTION: routing domain bit-packing is contract-owned; the map
     * passes the opaque src/dst word through without inventing a format. */
    words[1] = raw_word;
    return CSM_OK;
}

/* ------------------------------------------------------------------ */
/* SPI framing (delegates to fpga_ctrl_spi)                            */
/* ------------------------------------------------------------------ */
static csm_status_t map_spi(fpga_spi_status_t st)
{
    switch (st) {
    case FPGA_SPI_OK:        return CSM_OK;
    case FPGA_SPI_ERR_NULL:  return CSM_ERR_NULL;
    case FPGA_SPI_ERR_BOUNDS:return CSM_ERR_BOUNDS;
    default:                 return CSM_ERR_ARG;
    }
}

csm_status_t csm_build_param_write(const uint32_t words[2], uint8_t addr,
                                   uint8_t commit, uint8_t *out,
                                   size_t out_cap, size_t *out_len)
{
    if (words == NULL) {
        return CSM_ERR_NULL;
    }
    return map_spi(fpga_spi_build_write(addr, words, (uint8_t)CSM_DESC_WORDS,
                                      commit, out, out_cap, out_len));
}

csm_status_t csm_build_commit(uint8_t *out, size_t out_cap, size_t *out_len)
{
    uint32_t w = 0u;   /* 0x85 COMMIT: any write strobes reg_commit_req */
    return map_spi(fpga_spi_build_write(FPGA_SPI_REG_COMMIT, &w, 1u, 0u,
                                      out, out_cap, out_len));
}

csm_status_t csm_build_epoch_set(uint16_t epoch, uint8_t *out,
                                 size_t out_cap, size_t *out_len)
{
    uint32_t w = (uint32_t)epoch;   /* 0x82 EPOCH RW [15:0] */
    return map_spi(fpga_spi_build_write(FPGA_SPI_REG_EPOCH, &w, 1u, 0u,
                                      out, out_cap, out_len));
}

int csm_afe_interlock_ok(unsigned pad_ord, unsigned phantom_ord)
{
    if (pad_ord > 1u || phantom_ord > 1u) {
        return 0;
    }
    if (pad_ord == 1u && phantom_ord == 1u) {
        return 0;   /* pad_in (K_LINE=1) blocks phantom on (K_48V=1) */
    }
    return 1;
}
