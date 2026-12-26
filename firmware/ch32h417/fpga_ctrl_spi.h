/*
 * fpga_ctrl_spi.h - CH32H417 SPI2 frame client for the FPGA spi_ctrl_bridge
 *                   (Qwen Handoff 3, GAP-17 atomic_ctrl_regbank client).
 *
 * Repo   : diy-aes67-mixer (fpga/rtl/spi_ctrl_bridge.sv is the wire peer;
 *          params/fpga_and_latency.yaml bank35_budget.ch32_spi2_irq_pins=5).
 * Target : CH32H417 SPI2 master (mode 0) + host unit tests.
 *
 * Pure portable C99. No RTOS, no HAL, no dynamic allocation. This module only
 * builds/parses frames; the platform feeds the bytes through a full-duplex
 * SPI2 transfer (CS_N asserted for the whole frame) and returns the MISO
 * bytes for fpga_spi_parse_read().
 *
 * Wire protocol (MSB first, must match spi_ctrl_bridge.sv bit-for-bit):
 *   WRITE frame: [CMD][ADDR][LEN][payload LEN bytes][CRC8]
 *     CRC-8: poly 0x07, init 0x00, no reflect, xorout 0x00 ("CRC-8"),
 *     covers CMD..last payload byte. LEN = 4*nwords, 1..16 words.
 *   READ frame:  [CMD][ADDR][LEN][CRC8 over the 3 header bytes], then the
 *     master clocks 4*nwords+1 dummy bytes (0x00). Slave MISO: 0x00 during
 *     the 4 header bytes, then 4*nwords data bytes (MSB-first per word),
 *     then CRC8 over the data bytes only. On a slave-side header error every
 *     post-header MISO byte is 0xFF (guaranteed CRC failure: CRC8(0xFF*n) !=
 *     0xFF for all n in {4,8,..,64}); fpga_spi_parse_read() reports
 *     FPGA_SPI_ERR_SLAVE for that marker.
 *
 *   CMD: bit7 READ, bit6 BURST (nwords>1), bit5 COMMIT_REQ (write only),
 *        bit4 RD_SEL_SHADOW (regbank read only), bits3:0 = 0.
 *   ADDR: 0x00..0x1F regbank word (ADDR+nwords <= 32); 0x80..0xFF bridge
 *         registers (single word, no commit, no shadow select).
 *
 * Timing contract (see RTL header): f_SCLK <= f_clk/12 (<= 8.33 MHz at
 *   100 MHz clk; recommend <= 4 MHz), CS_N held >= 6 clk after the last
 *   SCLK rising edge, and poll STATUS.busy==0 before the next frame.
 */
#ifndef FPGA_CTRL_SPI_H
#define FPGA_CTRL_SPI_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
/* Wire constants (shared with fpga/rtl/spi_ctrl_bridge.sv)            */
/* ------------------------------------------------------------------ */
#define FPGA_SPI_CRC_POLY       0x07u
#define FPGA_SPI_MAX_WORDS      16u
#define FPGA_SPI_REG_NUM_REGS   32u   /* atomic_ctrl_regbank NUM_REGS default */
#define FPGA_SPI_REG_NUM_REGS_64 64u  /* mixer_fpga_top M3A_NUM_REGS default */
#define FPGA_SPI_HDR_BYTES      3u
#define FPGA_SPI_CRC_BYTES      1u
#define FPGA_SPI_MAX_FRAME      (FPGA_SPI_HDR_BYTES + 4u*FPGA_SPI_MAX_WORDS + FPGA_SPI_CRC_BYTES)

#define FPGA_SPI_CMD_READ       0x80u
#define FPGA_SPI_CMD_BURST      0x40u
#define FPGA_SPI_CMD_COMMIT     0x20u
#define FPGA_SPI_CMD_SHADOW     0x10u

#define FPGA_SPI_ADDR_BRIDGE    0x80u
#define FPGA_SPI_REG_STATUS     0x80u
#define FPGA_SPI_REG_IRQ_EN     0x81u
#define FPGA_SPI_REG_EPOCH      0x82u
#define FPGA_SPI_REG_SCRATCH    0x83u
#define FPGA_SPI_REG_ACTIVE_EPOCH 0x84u
#define FPGA_SPI_REG_COMMIT     0x85u

/* STATUS word bits (0x80) */
#define FPGA_SPI_ST_CRC_ERR     0x00000001u  /* sticky, W1C */
#define FPGA_SPI_ST_PROTO_ERR   0x00000002u  /* sticky, W1C */
#define FPGA_SPI_ST_BUSY        0x00000004u  /* post-frame replay active */
#define FPGA_SPI_ST_COMMIT_PENDING 0x00000008u
#define FPGA_SPI_ST_SHADOW_DIRTY   0x00000010u
#define FPGA_SPI_ST_COMMIT_DONE    0x00000020u  /* sticky, W1C */
#define FPGA_SPI_ST_CONFLICT_SHIFT 8u        /* [23:8] drop_conflict_cnt */
#define FPGA_SPI_ST_CONFLICT_MASK  0x00FFFF00u

/* IRQ_EN word bits (0x81) */
#define FPGA_SPI_IRQ_ERR        0x01u
#define FPGA_SPI_IRQ_COMMIT_DONE 0x02u

/* ------------------------------------------------------------------ */
/* Status codes                                                        */
/* ------------------------------------------------------------------ */
typedef enum {
    FPGA_SPI_OK = 0,
    FPGA_SPI_ERR_NULL   = 1,   /* NULL argument                              */
    FPGA_SPI_ERR_BOUNDS = 2,   /* output buffer too small                    */
    FPGA_SPI_ERR_ARG    = 3,   /* nwords/addr/flag combination illegal       */
    FPGA_SPI_ERR_LENGTH = 4,   /* rx length != 4 + 4*nwords + 1              */
    FPGA_SPI_ERR_PROTO  = 5,   /* MISO header bytes not 0x00                 */
    FPGA_SPI_ERR_CRC    = 6,   /* read payload CRC mismatch                  */
    FPGA_SPI_ERR_SLAVE  = 7    /* slave 0xFF error marker (device-side error)*/
} fpga_spi_status_t;

/* ------------------------------------------------------------------ */
/* API                                                                 */
/* ------------------------------------------------------------------ */
/* CRC-8: poly 0x07, init 0x00, no reflect, xorout 0x00. */
uint8_t fpga_spi_crc8(const uint8_t *data, size_t len);

/* Explicit bank-depth variants (ECO-006 / Q2 Option A).
 * bank_regs must be exactly 32 (FPGA_SPI_REG_NUM_REGS) or
 * 64 (FPGA_SPI_REG_NUM_REGS_64); any other value returns FPGA_SPI_ERR_ARG. */
fpga_spi_status_t fpga_spi_build_write_ex(uint8_t addr, const uint32_t *words,
                                          uint8_t nwords, uint8_t commit,
                                          uint8_t bank_regs,
                                          uint8_t *out, size_t out_cap,
                                          size_t *out_len);

fpga_spi_status_t fpga_spi_build_read_ex(uint8_t addr, uint8_t nwords,
                                         uint8_t shadow, uint8_t bank_regs,
                                         uint8_t out[4]);

/* Build a WRITE frame (header + payload + CRC8). commit!=0 sets CMD[5].
 * BURST is set automatically iff nwords > 1. out_len receives 4+4*nwords.
 * Wrapper targeting FPGA_SPI_REG_NUM_REGS (32). */
fpga_spi_status_t fpga_spi_build_write(uint8_t addr, const uint32_t *words,
                                       uint8_t nwords, uint8_t commit,
                                       uint8_t *out, size_t out_cap,
                                       size_t *out_len);

/* Build the 4-byte READ request header (CMD/ADDR/LEN/CRC8). shadow!=0 reads
 * the shadow bank (regbank space only). After sending these 4 bytes the
 * master must clock fpga_spi_read_total(nwords)-4 more dummy bytes.
 * Wrapper targeting FPGA_SPI_REG_NUM_REGS (32). */
fpga_spi_status_t fpga_spi_build_read(uint8_t addr, uint8_t nwords,
                                      uint8_t shadow, uint8_t out[4]);

/* Total bytes of a READ transaction (request header + data + slave CRC). */
size_t fpga_spi_read_total(uint8_t nwords);

/* Parse the MISO bytes of a READ transaction (rx_len must equal
 * fpga_spi_read_total(nwords)). Verifies header zeros, the slave error
 * marker and the payload CRC8, then unpacks nwords big-endian words. */
fpga_spi_status_t fpga_spi_parse_read(const uint8_t *rx, size_t rx_len,
                                      uint32_t *words, uint8_t nwords);

#ifdef __cplusplus
}
#endif
#endif /* FPGA_CTRL_SPI_H */
