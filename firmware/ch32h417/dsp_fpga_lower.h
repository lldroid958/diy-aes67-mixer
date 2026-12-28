/*
 * dsp_fpga_lower.h - GAP-20 Bit-Exact DSP Lowering Pass
 *                    (dsp_ctrl_graph + user params -> m3a_system_top.sv descriptors -> fpga_ctrl_spi).
 *
 * Pure portable C99 (-std=c99 -Wall -Wextra -Werror), zero dynamic allocation.
 *
 * Matches the frozen Gate A1 oracles and RTL bit-for-bit:
 *   - fpga/golden/svf_tpt/svf_model.py      (Q2.33 35-bit signed SVF coeffs)
 *   - fpga/golden/compressor/comp_model.py  (Q9.15 dB / Q0.31 ballistics)
 *   - fpga/rtl/m3a_system_top.sv            (64-bit LO/HI descriptor pairs)
 *   - fpga/rtl/spi_ctrl_bridge.sv           (CRC-8 SPI2 burst framing via fpga_ctrl_spi)
 */
#ifndef DSP_FPGA_LOWER_H
#define DSP_FPGA_LOWER_H

#include "dsp_ctrl_graph.h"
#include "fpga_ctrl_spi.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
/* m3a_system_top / mixer_fpga_top register & descriptor layout        */
/* (8-ch default: M3A_BBR=2, M3A_DESC_BASE=4 => 14 pairs @ 32w,        */
/*  30 pairs @ 64w)                                                    */
/* ------------------------------------------------------------------ */
#define DFL_M3A_NUM_CH          8u
#define DFL_M3A_NUM_REGS        64u
#define DFL_M3A_BBR             (((DFL_M3A_NUM_CH * 5u) + 31u) / 32u)  /* 2 */
#define DFL_M3A_DESC_BASE       (DFL_M3A_BBR + 2u)                     /* 4 */
#define DFL_M3A_MAX_DESC_32     ((FPGA_SPI_REG_NUM_REGS - DFL_M3A_DESC_BASE) / 2u)    /* 14 */
#define DFL_M3A_MAX_DESC_64     ((FPGA_SPI_REG_NUM_REGS_64 - DFL_M3A_DESC_BASE) / 2u) /* 30 */
#define DFL_M3A_MAX_DESC        ((DFL_M3A_NUM_REGS - DFL_M3A_DESC_BASE) / 2u)         /* 30 */

#define DFL_SVF_COEFF_FRAC      33u     /* frozen Gate A1 Q2.33 */
#define DFL_COMP_GR_FRAC        15u     /* frozen Gate A1 Q9.15 dB */
#define DFL_COMP_COEFF_FRAC     31u     /* frozen Gate A1 Q0.31 */
#define DFL_MAX_DELAY_SAMPLES   1024u   /* pdc_delay_and_ping MAX_DELAY */
#define DFL_TOP_ABI_VERSION     0x01u   /* ECO-006 telemetry ABI */

/* ------------------------------------------------------------------ */
/* ECO-006 RO SPI2 telemetry register map (bridge space 0x86..0xFF)    */
/* ------------------------------------------------------------------ */
#define DFL_SPI_REG_PATCH_CAPS 0x8Fu
#define DFL_SPI_REG_DESC_CAPS 0x8Eu /* [15:8] descriptor base, [0] five-bit indices */
#define DFL_SPI_REG_TOP_CAPS        0x86u
#define DFL_SPI_REG_TOP_PDC_CAPS    0x87u
#define DFL_SPI_REG_INS_STATUS      0x88u
#define DFL_SPI_REG_INS_FAULT_CHAN  0x89u
#define DFL_SPI_REG_INS_REJ_CNT_01  0x8Au
#define DFL_SPI_REG_INS_REJ_CNT_23  0x8Bu
#define DFL_SPI_REG_INS_BYPASS_01   0x8Cu
#define DFL_SPI_REG_INS_BYPASS_23   0x8Du
#define DFL_SPI_REG_INS_ACT_CFG(stg, ch) \
    ((uint8_t)(0x90u + (((unsigned)(stg) & 3u) << 4) + ((unsigned)(ch) & 0xFu)))
#define DFL_SPI_REG_PDC_STATUS      0xD0u
#define DFL_SPI_REG_PDC_FLAGS_0     0xD1u
#define DFL_SPI_REG_PDC_PING_FL0    0xD2u
#define DFL_SPI_REG_PDC_PING_FL1    0xD3u
#define DFL_SPI_REG_PDC_CH_EN_MASK  0xD4u
#define DFL_SPI_REG_PDC_PING_THRESH 0xD5u
#define DFL_SPI_REG_PDC_CH_DELAY(ch) ((uint8_t)(0xE0u + ((unsigned)(ch) & 0xFu)))
#define DFL_SPI_REG_PDC_CH_PING(ch)  ((uint8_t)(0xF0u + ((unsigned)(ch) & 0xFu)))

/* Console stage codes (d_hi[25:24] in mixer_fpga_top.sv) */
typedef enum {
    DFL_STAGE_STRIP  = 0u,
    DFL_STAGE_BUS    = 1u,
    DFL_STAGE_MAIN   = 2u,
    DFL_STAGE_MATRIX = 3u
} dfl_stage_t;

/* Lowering target (m3a_system_top ignores d_hi[25:24] -> requires STRIP) */
typedef enum {
    DFL_TARGET_M3A_SYSTEM_TOP = 0u,
    DFL_TARGET_MIXER_FPGA_TOP = 1u,
    /* Only after confirming DFL_SPI_REG_DESC_CAPS bit 0 on this device. */
    DFL_TARGET_CONSOLE_WIDE = 2u
} dfl_target_t;

/* Descriptor opcodes (d_hi[5:3]) */
typedef enum {
    DFL_OP_NOP          = 0u,
    DFL_OP_EQ_WE        = 1u,
    DFL_OP_COMP_WE      = 2u,
    DFL_OP_ROUTE_WE     = 3u,
    DFL_OP_EQ_COMMIT    = 4u,
    DFL_OP_COMP_COMMIT  = 5u,
    DFL_OP_ROUTE_COMMIT = 6u,
    DFL_OP_EXT          = 7u   /* ECO-006 extended opcodes (subop in d_hi[2:0]) */
} dfl_opcode_t;

/* ECO-006 extended sub-opcodes (d_hi[2:0] when opcode == DFL_OP_EXT) */
typedef enum {
    DFL_EXT_INS_COMMIT      = 0u,
    DFL_EXT_INS_BYPASS      = 1u,
    DFL_EXT_INS_FAULT_CLR   = 2u,  /* one-shot, cmd_seq in d_hi[29:26] */
    DFL_EXT_PDC_GLOBAL      = 3u,
    DFL_EXT_PDC_CHAN        = 4u,
    DFL_EXT_PDC_PING_THRESH = 5u,
    DFL_EXT_BYPASS_MASK     = 7u,
    DFL_EXT_PDC_PING_CMD    = 6u   /* one-shot, cmd_seq in d_hi[29:26] */
} dfl_ext_subop_t;

/* insert_tap_router fault codes (2 bits per stage in INS_STATUS) */
typedef enum {
    DFL_INS_FAULT_NONE      = 0u,
    DFL_INS_FAULT_SELF_LOOP = 1u,
    DFL_INS_FAULT_BUS_CYCLE = 2u
} dfl_ins_fault_code_t;

/* biquad_cascade_5band.sv ftype codes (d_hi[22:20]) */
typedef enum {
    DFL_FTYPE_BELL       = 0u,
    DFL_FTYPE_LOW_SHELF  = 1u,
    DFL_FTYPE_HIGH_SHELF = 2u,
    DFL_FTYPE_HPF        = 3u,
    DFL_FTYPE_LPF        = 4u
} dfl_eq_ftype_t;

/* compressor_core.sv detector codes (d_hi[23]) */
typedef enum {
    DFL_DET_PEAK = 0u,
    DFL_DET_RMS  = 1u
} dfl_comp_det_t;

typedef enum {
    DFL_OK          = 0,
    DFL_ERR_NULL    = 1,
    DFL_ERR_ARG     = 2,
    DFL_ERR_FULL    = 3,   /* exceeds DFL_M3A_MAX_DESC descriptor pairs */
    DFL_ERR_BOUNDS  = 4,   /* output SPI buffer/frame cap too small */
    DFL_ERR_SPI     = 5
} dfl_status_t;

/* User-unit parameter inputs */
typedef struct {
    double         fs_hz;
    dfl_eq_ftype_t ftype;
    double         f0_hz;
    double         q;
    double         gain_db;
} dfl_eq_params_t;

typedef struct {
    double         fs_hz;
    double         threshold_db;
    double         ratio;
    double         knee_db;
    double         attack_ms;
    double         release_ms;
    double         makeup_db;
    dfl_comp_det_t detector;
    double         rms_ms;
} dfl_comp_params_t;

/* Quantized 8-word packets matching frozen Python oracles bit-for-bit */
typedef struct {
    int64_t        w[8];   /* Q2.33 signed 35-bit: a1, a2, g/4, k/16, dhp/16, dbp/16, dlp/16, G/16 */
    dfl_eq_ftype_t ftype;
} dfl_svf_packet_t;

typedef struct {
    int32_t        w[8];   /* 0:T_q 1:W_q 2:slope_q 3:knee_q 4:bA_q 5:bR_q 6:bRMS_q 7:mk_q */
    dfl_comp_det_t detector;
} dfl_comp_packet_t;

/* One 64-bit descriptor pair (LO, HI) in m3a_system_top.sv active_regs */
typedef struct {
    uint32_t lo;
    uint32_t hi;
} dfl_desc_t;

typedef struct {
    dfl_desc_t desc[DFL_M3A_MAX_DESC];
    uint8_t    count;
} dfl_batch_t;

/* ECO-006 insert_tap_router commit payload */
typedef struct {
    uint8_t  en;
    uint8_t  tap_post;     /* 0 = Pre-DSP, 1 = Post-DSP */
    uint8_t  ext_rt;       /* 0 = zero-delay digital, 1 = external RT */
    uint8_t  dst_id;
    uint8_t  src_id;
    uint16_t bus_zd_mask;
} dfl_insert_cfg_t;

/* ECO-006 pdc_delay_and_ping per-channel config payload */
typedef struct {
    uint16_t d_manual;            /* 0..1024 */
    uint16_t l_internal;          /* 0..1024 */
    uint16_t ext_insert_latency;  /* 0..1024 */
    uint8_t  insert_lat_use_ext;  /* 0 = ping_latency, 1 = ext_insert_latency */
} dfl_pdc_chan_cfg_t;

/* ECO-006 decoded RO telemetry structs */
typedef struct {
    uint8_t n_strips;
    uint8_t n_buses;
    uint8_t n_main;
    uint8_t n_matrix;
} dfl_top_caps_t;

typedef struct {
    uint16_t pdc_max_delay;
    uint8_t  num_regs;
    uint8_t  abi_version;
} dfl_pdc_caps_t;

typedef struct {
    uint8_t  cfg_ready_mask;       /* [3:0] per stage */
    uint8_t  fault_latched_mask;   /* [3:0] per stage */
    uint8_t  any_fault_latched;
    uint8_t  con_replay_busy;
    uint8_t  sat_sticky;
    uint8_t  sat_any;
    uint8_t  last_fclr_seq;        /* 4-bit seq */
    uint8_t  last_ping_seq;        /* 4-bit seq */
    dfl_ins_fault_code_t fault_code[4];
    uint8_t  fault_chan[4];
    uint16_t reject_count[4];
    uint16_t bypass_mask[4];
} dfl_ins_status_t;

typedef struct {
    uint8_t dst_id;
    uint8_t src_id;
    uint8_t en;
    uint8_t tap_post;
    uint8_t ext_rt;
    uint8_t bypass;
} dfl_ins_act_cfg_t;

typedef struct {
    uint16_t group_l_max;
    uint8_t  bus_en;
    uint16_t pdc_cap;
    uint16_t clamped_mask;
    uint16_t xfade_active_mask;
    uint16_t ping_busy_mask;
    uint16_t ping_mute_mask;
    uint16_t ping_valid_mask;
    uint16_t ping_timeout_mask;
    uint16_t ch_en_mask;
    uint16_t use_ext_mask;
    uint32_t ping_thresh;
} dfl_pdc_status_t;

typedef struct {
    uint16_t target_delay;
    uint16_t active_delay;
    uint8_t  xfade_pos;
    uint8_t  clamped;
    uint8_t  xfade_active;
    uint8_t  in_sat;
    uint8_t  sat;
    uint16_t ping_latency;
    uint8_t  ping_valid;
    uint8_t  ping_busy;
    uint8_t  ping_mute;
    uint8_t  ping_timeout;
    uint8_t  insert_lat_use_ext;
    uint16_t d_manual;
} dfl_pdc_ch_status_t;

/* ------------------------------------------------------------------ */
/* Bit-exact quantization (matches fpga/golden/ oracles)               */
/* ------------------------------------------------------------------ */
dfl_status_t dfl_quantize_svf(const dfl_eq_params_t *p, dfl_svf_packet_t *out);
dfl_status_t dfl_quantize_comp(const dfl_comp_params_t *p, dfl_comp_packet_t *out);

/* ------------------------------------------------------------------ */
/* Descriptor packing & batch builder                                  */
/* ------------------------------------------------------------------ */
void dfl_batch_reset(dfl_batch_t *batch);

/* Pack LIVE_CTRL (reg0) for m3a_system_top.sv. */
uint32_t dfl_pack_live_ctrl(uint8_t force_backup, uint8_t auto_recover,
                            uint8_t clear_fault, uint8_t bypass_eq_mask,
                            uint8_t bypass_comp_mask);

/* Next non-zero 4-bit one-shot command sequence number (1..15). */
uint8_t dfl_next_oneshot_seq(uint8_t prev_seq);

/* Stage-aware EQ/COMP/ROUTE builders (d_hi[25:24] = stage).
 * DFL_TARGET_M3A_SYSTEM_TOP rejects any stage != DFL_STAGE_STRIP. */
dfl_status_t dfl_batch_push_eq_band_stage(dfl_batch_t *batch, dfl_target_t target,
                                          dfl_stage_t stage, uint8_t chan,
                                          uint8_t band, const dfl_eq_params_t *p);
dfl_status_t dfl_batch_push_comp_stage(dfl_batch_t *batch, dfl_target_t target,
                                       dfl_stage_t stage, uint8_t chan,
                                       const dfl_comp_params_t *p);
dfl_status_t dfl_batch_push_route_stage(dfl_batch_t *batch, dfl_target_t target,
                                        dfl_stage_t stage, uint8_t src,
                                        uint8_t dst, uint32_t gain_q230);
dfl_status_t dfl_batch_push_route_commit_stage(dfl_batch_t *batch,
                                               dfl_target_t target,
                                               dfl_stage_t stage);

/* Append 8x EQ_WE + 1x EQ_COMMIT (9 descriptor pairs, STRIP stage). */
dfl_status_t dfl_batch_push_eq_band(dfl_batch_t *batch, uint8_t chan,
                                    uint8_t band, const dfl_eq_params_t *p);

/* Append 8x COMP_WE + 1x COMP_COMMIT (9 descriptor pairs, STRIP stage). */
dfl_status_t dfl_batch_push_comp(dfl_batch_t *batch, uint8_t chan,
                                 const dfl_comp_params_t *p);

/* Append 1x ROUTE_WE descriptor pair (STRIP stage). */
dfl_status_t dfl_batch_push_route(dfl_batch_t *batch, uint8_t src,
                                  uint8_t dst, uint32_t gain_q230);

/* Append 1x ROUTE_COMMIT descriptor pair (STRIP stage). */
dfl_status_t dfl_batch_push_route_commit(dfl_batch_t *batch);

/* ECO-006 insert_tap_router & pdc_delay_and_ping extended descriptor builders
 * (DFL_OP_EXT = 7, targeting mixer_fpga_top.sv). */
dfl_status_t dfl_batch_push_insert_commit(dfl_batch_t *batch, dfl_stage_t stage,
                                          uint8_t chan,
                                          const dfl_insert_cfg_t *cfg);
dfl_status_t dfl_batch_push_patch(dfl_batch_t *batch, uint8_t map, uint8_t slot, uint16_t value);
dfl_status_t dfl_batch_push_strip_delay(dfl_batch_t *batch, uint8_t strip, uint16_t delay);
dfl_status_t dfl_batch_push_bypass_mask(dfl_batch_t *batch, dfl_stage_t stage,
                                        uint8_t kind, uint32_t mask);
dfl_status_t dfl_batch_push_insert_bypass(dfl_batch_t *batch, dfl_stage_t stage,
                                          uint16_t bypass_mask);
dfl_status_t dfl_batch_push_insert_fault_clear(dfl_batch_t *batch,
                                               uint8_t stage_mask,
                                               uint8_t cmd_seq);
dfl_status_t dfl_batch_push_pdc_global(dfl_batch_t *batch, uint8_t bus_en,
                                       uint16_t pdc_cap, uint16_t ch_en_mask);
dfl_status_t dfl_batch_push_pdc_chan(dfl_batch_t *batch, uint8_t chan,
                                     const dfl_pdc_chan_cfg_t *cfg);
dfl_status_t dfl_batch_push_pdc_ping_thresh(dfl_batch_t *batch,
                                            uint32_t thresh_q23);
dfl_status_t dfl_batch_push_pdc_ping_cmd(dfl_batch_t *batch,
                                         uint16_t start_mask,
                                         uint16_t abort_mask,
                                         uint8_t cmd_seq);

/* Lower all non-zero strip->bus routes from dsp_ctrl_graph into a batch
 * (for strips 0..max_ch-1 -> buses 0..max_ch-1) + trailing ROUTE_COMMIT. */
dfl_status_t dfl_lower_graph_routes(const dcg_ctx_t *ctx, dfl_batch_t *batch,
                                    uint8_t max_ch);

/* Chunk a descriptor batch into spi_ctrl_bridge.sv WRITE frames (<=16 words each).
 * bank_regs must be 32 or 64. When prev_desc_count > batch->count, trailing
 * descriptor pairs batch->count..prev_desc_count-1 are zero-filled (valid=0)
 * to prevent stale replay. Sets COMMIT_REQ only on final frame when commit!=0. */
dfl_status_t dfl_batch_to_spi_frames_ex(const dfl_batch_t *batch,
                                        uint8_t reg_base,
                                        uint8_t bank_regs,
                                        uint8_t prev_desc_count,
                                        uint8_t commit,
                                        uint8_t frames_out[][FPGA_SPI_MAX_FRAME],
                                        size_t frame_lens_out[],
                                        size_t max_frames,
                                        size_t *num_frames_out);

/* Backward-compatible 32-word wrapper (bank_regs=32, prev_desc_count=0). */
dfl_status_t dfl_batch_to_spi_frames(const dfl_batch_t *batch,
                                     uint8_t reg_base,
                                     uint8_t commit,
                                     uint8_t frames_out[][FPGA_SPI_MAX_FRAME],
                                     size_t frame_lens_out[],
                                     size_t max_frames,
                                     size_t *num_frames_out);

/* ECO-006 telemetry SPI read-header builder (addr >= 0x80) and decoders. */
dfl_status_t dfl_build_telem_read(uint8_t addr, uint8_t bank_regs,
                                  uint8_t out_hdr[4]);
dfl_status_t dfl_decode_top_caps(uint32_t w, dfl_top_caps_t *out);
dfl_status_t dfl_decode_pdc_caps(uint32_t w, dfl_pdc_caps_t *out);
dfl_status_t dfl_decode_ins_status(uint32_t w_status, uint32_t w_fchan,
                                   uint32_t w_rej01, uint32_t w_rej23,
                                   uint32_t w_byp01, uint32_t w_byp23,
                                   dfl_ins_status_t *out);
dfl_status_t dfl_decode_ins_act_cfg(uint32_t w, dfl_ins_act_cfg_t *out);
dfl_status_t dfl_decode_pdc_status(uint32_t w_stat, uint32_t w_fl0,
                                   uint32_t w_pf0, uint32_t w_pf1,
                                   uint32_t w_mask, uint32_t w_thresh,
                                   dfl_pdc_status_t *out);
dfl_status_t dfl_decode_pdc_ch_status(uint32_t w_delay, uint32_t w_ping,
                                      dfl_pdc_ch_status_t *out);

#ifdef __cplusplus
}
#endif
#endif /* DSP_FPGA_LOWER_H */
