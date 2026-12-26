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
/* m3a_system_top.sv register & descriptor layout (NUM_CHANNELS=8, NUM_REGS=64) */
/* ------------------------------------------------------------------ */
#define DFL_M3A_NUM_CH          8u
#define DFL_M3A_NUM_REGS        64u
#define DFL_M3A_BBR             (((DFL_M3A_NUM_CH * 5u) + 31u) / 32u)  /* 2 */
#define DFL_M3A_DESC_BASE       (DFL_M3A_BBR + 2u)                     /* 4 */
#define DFL_M3A_MAX_DESC        ((DFL_M3A_NUM_REGS - DFL_M3A_DESC_BASE) / 2u) /* 30 */

#define DFL_SVF_COEFF_FRAC      33u     /* frozen Gate A1 Q2.33 */
#define DFL_COMP_GR_FRAC        15u     /* frozen Gate A1 Q9.15 dB */
#define DFL_COMP_COEFF_FRAC     31u     /* frozen Gate A1 Q0.31 */

/* m3a_system_top.sv descriptor opcodes (d_hi[5:3]) */
typedef enum {
    DFL_OP_NOP          = 0u,
    DFL_OP_EQ_WE        = 1u,
    DFL_OP_COMP_WE      = 2u,
    DFL_OP_ROUTE_WE     = 3u,
    DFL_OP_EQ_COMMIT    = 4u,
    DFL_OP_COMP_COMMIT  = 5u,
    DFL_OP_ROUTE_COMMIT = 6u
} dfl_opcode_t;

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

/* Append 8x EQ_WE + 1x EQ_COMMIT (9 descriptor pairs). */
dfl_status_t dfl_batch_push_eq_band(dfl_batch_t *batch, uint8_t chan,
                                    uint8_t band, const dfl_eq_params_t *p);

/* Append 8x COMP_WE + 1x COMP_COMMIT (9 descriptor pairs). */
dfl_status_t dfl_batch_push_comp(dfl_batch_t *batch, uint8_t chan,
                                 const dfl_comp_params_t *p);

/* Append 1x ROUTE_WE descriptor pair. */
dfl_status_t dfl_batch_push_route(dfl_batch_t *batch, uint8_t src,
                                  uint8_t dst, uint32_t gain_q230);

/* Append 1x ROUTE_COMMIT descriptor pair. */
dfl_status_t dfl_batch_push_route_commit(dfl_batch_t *batch);

/* Lower all non-zero strip->bus routes from dsp_ctrl_graph into a batch
 * (for strips 0..max_ch-1 -> buses 0..max_ch-1) + trailing ROUTE_COMMIT. */
dfl_status_t dfl_lower_graph_routes(const dcg_ctx_t *ctx, dfl_batch_t *batch,
                                    uint8_t max_ch);

/* Chunk a descriptor batch into spi_ctrl_bridge.sv WRITE frames (<=16 words each).
 * Starts at reg_base (default DFL_M3A_DESC_BASE = 4). Sets COMMIT_REQ only on
 * the final frame when commit != 0. */
dfl_status_t dfl_batch_to_spi_frames(const dfl_batch_t *batch,
                                     uint8_t reg_base,
                                     uint8_t commit,
                                     uint8_t frames_out[][FPGA_SPI_MAX_FRAME],
                                     size_t frame_lens_out[],
                                     size_t max_frames,
                                     size_t *num_frames_out);

#ifdef __cplusplus
}
#endif
#endif /* DSP_FPGA_LOWER_H */
