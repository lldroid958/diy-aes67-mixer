/*
 * ctrl_surface_map.h - GAP-13 / ECO-002 control-surface metadata bridge.
 *
 * Pure portable C99 (-std=c99 -Wall -Wextra -Werror), zero dynamic allocation.
 * Bridges params/control_metadata.yaml (stable uint16 parameter IDs, scopes,
 * ranges, steps, defaults, enum labels) to the atomic_ctrl_regbank shadow bank
 * through fpga_ctrl_spi.{h,c}. Lookup + bounds-clamp + step-quantize + encode.
 *
 * The YAML names the analog-front-end controls "in.*" (processing_location
 * analog_frontend); there are no literal "afe.*" parameter IDs. This map
 * therefore covers the eq.* / comp.* / delay.* / route.* templates plus the
 * in.* AFE controls and the read-only afe.afe_sequence state enum.
 */
#ifndef CTRL_SURFACE_MAP_H
#define CTRL_SURFACE_MAP_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CSM_MAX_ENUM      8u   /* >= largest mapped enum (afe.afe_sequence = 7) */
#define CSM_DESC_WORDS    2u   /* descriptor word0 + value word1 */

/* ASSUMPTION: uniform signed value word = round(value * 10^4) user units.
 * Exact for every contracted step/default (<= 4 decimals); max magnitude
 * 20000 Hz * 1e4 = 2.0e8 < 2^31. Crosspoint gain overrides this with Q2.30. */
#define CSM_VALUE_SCALE   10000.0

/* Q2.30 crosspoint gain words (tdm_crossbar_router.yaml interface.gain_word_format). */
#define CSM_Q230_UNITY    0x40000000u  /* 2^30 = unity EXACT */
#define CSM_Q230_MAX      0x7FFFFFFFu  /* (2^31 - 1) contract max word */

/* ASSUMPTION: descriptor word0 layout (RTL regbank is a generic 32x32 bank;
 * no per-parameter address map exists in fpga/rtl). [31:16]=num_id,
 * [15:12]=scope code, [11:6]=instance index, [5:3]=band, [2:0]=type code. */
#define CSM_W0_NUM_SHIFT   16u
#define CSM_W0_SCOPE_SHIFT 12u
#define CSM_W0_INDEX_SHIFT 6u
#define CSM_W0_BAND_SHIFT  3u

typedef enum {
    CSM_T_NUMBER = 0, CSM_T_ENUM = 1, CSM_T_BOOL = 2,
    CSM_T_ACTION = 3, CSM_T_INDEX = 4, CSM_T_ROUTING = 5
} csm_type_t;

typedef enum {
    CSM_CURVE_LINEAR = 0, CSM_CURVE_LOG = 1,
    CSM_CURVE_STEPPED = 2, CSM_CURVE_NONE = 3
} csm_curve_t;

/* Scope codes 1..6 (0 reserved, mirrors num_id 0 reserved). Mask bit = 1<<code. */
typedef enum {
    CSM_SCOPE_CHANNEL_STRIP = 1, CSM_SCOPE_MIX_BUS = 2, CSM_SCOPE_MAIN = 3,
    CSM_SCOPE_MATRIX = 4, CSM_SCOPE_OUTPUT = 5, CSM_SCOPE_UNIT = 6
} csm_scope_t;

#define CSM_SC_CHANNEL_STRIP (1u << CSM_SCOPE_CHANNEL_STRIP)
#define CSM_SC_MIX_BUS       (1u << CSM_SCOPE_MIX_BUS)
#define CSM_SC_MAIN          (1u << CSM_SCOPE_MAIN)
#define CSM_SC_MATRIX        (1u << CSM_SCOPE_MATRIX)
#define CSM_SC_OUTPUT        (1u << CSM_SCOPE_OUTPUT)
#define CSM_SC_UNIT          (1u << CSM_SCOPE_UNIT)

/* Row flags. */
#define CSM_F_PROVISIONAL  0x01u  /* PENDING_DECISION, numbers present (GAP-06) */
#define CSM_F_UNCONTRACTED 0x02u  /* PENDING_DECISION, min/max/default null     */
#define CSM_F_MUTE_MIN     0x04u  /* min sentinel "mute" (exact gain word 0)    */
#define CSM_F_Q230         0x08u  /* value word is Q2.30 linear gain, not x1e4  */
#define CSM_F_CH1_4        0x10u  /* available_on_indices 1..4 only             */

typedef enum {
    CSM_OK = 0,
    CSM_ERR_NULL = 1,          /* NULL argument                          */
    CSM_ERR_ID = 2,            /* unknown parameter ID                   */
    CSM_ERR_ARG = 3,           /* bad scope/index/band/value/ordinal/addr*/
    CSM_ERR_TYPE = 4,          /* operation invalid for this type        */
    CSM_ERR_UNCONTRACTED = 5,  /* range not yet contracted (GAP-06)      */
    CSM_ERR_BOUNDS = 6         /* output buffer too small                */
} csm_status_t;

typedef struct {
    uint8_t count;
    const char *values[CSM_MAX_ENUM];
    const char *labels[CSM_MAX_ENUM];
} csm_enum_t;

/* One row per mapped parameter template. Field order is parsed by
 * tools/test_ctrl_surface_map_sync.py; NAN marks a YAML null. For enum/bool
 * rows `def` holds the default ordinal / 0..1. */
typedef struct {
    const char *id;
    uint16_t num_id;
    uint8_t type;
    uint8_t curve;
    uint8_t scopes;
    uint8_t flags;
    double min;
    double max;
    double step;
    double def;
    uint8_t det_oct;
    uint8_t det_dec;
    const double *steps;
    uint8_t steps_count;
    const csm_enum_t *en;
} csm_param_t;

/* Read-only +48V / pad / XFMR switching state enum (afe.afe_sequence). */
extern const csm_enum_t csm_afe_sequence;

const csm_param_t *csm_table(void);
size_t csm_count(void);
const csm_param_t *csm_find_id(const char *id);
const csm_param_t *csm_find_num(uint16_t num_id);
unsigned csm_scope_count(unsigned scope_code);
unsigned csm_eq_band_count(unsigned scope_code);

csm_status_t csm_instance_ok(const csm_param_t *p, unsigned scope,
                             unsigned index, unsigned band);
csm_status_t csm_quantize(const csm_param_t *p, double in, double *out);
csm_status_t csm_value_word(const csm_param_t *p, double qval, uint32_t *word);
csm_status_t csm_enum_ordinal(const csm_param_t *p, const char *value,
                              unsigned *ord);
const char *csm_enum_label(const csm_param_t *p, unsigned ord);
csm_status_t csm_default_word(const csm_param_t *p, uint32_t *word);

csm_status_t csm_encode_number(const csm_param_t *p, unsigned scope,
                               unsigned index, unsigned band, double request,
                               uint32_t words[2], double *applied);
csm_status_t csm_encode_enum(const csm_param_t *p, unsigned scope,
                             unsigned index, unsigned band, const char *value,
                             uint32_t words[2]);
csm_status_t csm_encode_bool(const csm_param_t *p, unsigned scope,
                             unsigned index, unsigned band, int value,
                             uint32_t words[2]);
csm_status_t csm_encode_routing(const csm_param_t *p, unsigned scope,
                                unsigned index, uint32_t raw_word,
                                uint32_t words[2]);

csm_status_t csm_build_param_write(const uint32_t words[2], uint8_t addr,
                                   uint8_t commit, uint8_t *out,
                                   size_t out_cap, size_t *out_len);
csm_status_t csm_build_commit(uint8_t *out, size_t out_cap, size_t *out_len);
csm_status_t csm_build_epoch_set(uint16_t epoch, uint8_t *out,
                                 size_t out_cap, size_t *out_len);

/* K_LINE=1 (pad_in) blocks K_48V=1 (on). Ordinals from YAML values order. */
int csm_afe_interlock_ok(unsigned pad_ord, unsigned phantom_ord);

#ifdef __cplusplus
}
#endif
#endif /* CTRL_SURFACE_MAP_H */
