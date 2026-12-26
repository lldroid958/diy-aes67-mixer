/*
 * test_fpga_ctrl_spi.c - host unit tests for the SPI2 FPGA control client.
 *
 * Build:
 *   gcc -std=c99 -Wall -Wextra -Werror -O2 \
 *     firmware/ch32h417/fpga_ctrl_spi.c firmware/ch32h417/test_fpga_ctrl_spi.c \
 *     -o build/test_fpga_ctrl_spi
 *
 * Prints "TEST_FPGA_CTRL_SPI: PASS" only if every assertion passes.
 * Golden wire vectors are shared byte-for-byte with the RTL testbench
 * fpga/sim/tb_spi_ctrl_bridge.sv (C99 <-> SystemVerilog CRC/framing parity).
 */
#include "fpga_ctrl_spi.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("TEST_FPGA_CTRL_SPI: FAIL %s:%d: %s\n", __FILE__,         \
                   __LINE__, #cond);                                         \
            exit(1);                                                         \
        }                                                                    \
    } while (0)

/* ---------------- golden wire vectors (shared with the RTL TB) ---------------- */
static const uint8_t golden_wr_single[8] = {
    0x20,0x03,0x04,0xDE,0xAD,0x00,0x03,0x8C
};
static const uint8_t golden_wr_burst4[20] = {
    0x40,0x08,0x10,
    0x11,0x11,0x11,0x11, 0x22,0x22,0x22,0x22,
    0x33,0x33,0x33,0x33, 0x44,0x44,0x44,0x44, 0xA2
};
static const uint8_t golden_rd_active4[4] = { 0xC0,0x08,0x10,0x55 };
static const uint8_t golden_rd_shadow1[4] = { 0x90,0x03,0x04,0x8A };
static const uint8_t golden_irq_en[8] = {
    0x00,0x81,0x04,0x00,0x00,0x00,0x03,0x43
};
static const uint8_t golden_scratch[8] = {
    0x00,0x83,0x04,0xCA,0xFE,0xBA,0xBE,0x90
};
static const uint8_t golden_commit[8] = {
    0x00,0x85,0x04,0x00,0x00,0x00,0x00,0xEE
};
static const uint8_t golden_rd_status[4] = { 0x80,0x80,0x04,0xA1 };

static void test_crc8(void)
{
    unsigned n;
    CHECK(fpga_spi_crc8((const uint8_t *)"123456789", 9) == 0xF4u);
    CHECK(fpga_spi_crc8(NULL, 9) == 0x00u);
    CHECK(fpga_spi_crc8((const uint8_t *)"", 0) == 0x00u);
    /* RTL error-marker contract: CRC8(0xFF*n) != 0xFF for every legal LEN */
    for (n = 4u; n <= 64u; n += 4u) {
        uint8_t ff[64];
        memset(ff, 0xFF, n);
        CHECK(fpga_spi_crc8(ff, n) != 0xFFu);
    }
    printf("  crc8 check value + 0xFF marker contract: ok\n");
}

static void test_golden_vectors(void)
{
    uint8_t f[FPGA_SPI_MAX_FRAME];
    size_t n = 0;
    uint32_t w[4];
    uint8_t hdr[4];

    w[0] = 0xDEAD0003u;
    CHECK(fpga_spi_build_write(0x03, w, 1, 1, f, sizeof(f), &n) == FPGA_SPI_OK);
    CHECK(n == sizeof(golden_wr_single));
    CHECK(memcmp(f, golden_wr_single, n) == 0);

    w[0] = 0x11111111u; w[1] = 0x22222222u;
    w[2] = 0x33333333u; w[3] = 0x44444444u;
    CHECK(fpga_spi_build_write(0x08, w, 4, 0, f, sizeof(f), &n) == FPGA_SPI_OK);
    CHECK(n == sizeof(golden_wr_burst4));
    CHECK(memcmp(f, golden_wr_burst4, n) == 0);

    CHECK(fpga_spi_build_read(0x08, 4, 0, hdr) == FPGA_SPI_OK);
    CHECK(memcmp(hdr, golden_rd_active4, 4) == 0);
    CHECK(fpga_spi_build_read(0x03, 1, 1, hdr) == FPGA_SPI_OK);
    CHECK(memcmp(hdr, golden_rd_shadow1, 4) == 0);
    CHECK(fpga_spi_build_read(0x80, 1, 0, hdr) == FPGA_SPI_OK);
    CHECK(memcmp(hdr, golden_rd_status, 4) == 0);

    w[0] = 0x00000003u;
    CHECK(fpga_spi_build_write(FPGA_SPI_REG_IRQ_EN, w, 1, 0, f, sizeof(f), &n)
          == FPGA_SPI_OK);
    CHECK(n == 8 && memcmp(f, golden_irq_en, 8) == 0);
    w[0] = 0xCAFEBABEu;
    CHECK(fpga_spi_build_write(FPGA_SPI_REG_SCRATCH, w, 1, 0, f, sizeof(f), &n)
          == FPGA_SPI_OK);
    CHECK(n == 8 && memcmp(f, golden_scratch, 8) == 0);
    w[0] = 0x00000000u;
    CHECK(fpga_spi_build_write(FPGA_SPI_REG_COMMIT, w, 1, 0, f, sizeof(f), &n)
          == FPGA_SPI_OK);
    CHECK(n == 8 && memcmp(f, golden_commit, 8) == 0);
    printf("  golden wire vectors (write/burst/read/bridge): ok\n");
}

static void test_read_roundtrip(void)
{
    uint8_t hdr[4];
    uint8_t rx[4 + 4*FPGA_SPI_MAX_WORDS + 1];
    uint32_t w[FPGA_SPI_MAX_WORDS], got[FPGA_SPI_MAX_WORDS];
    uint8_t n;
    unsigned i;

    for (n = 1u; n <= FPGA_SPI_MAX_WORDS; n++) {
        size_t total = fpga_spi_read_total(n);
        CHECK(fpga_spi_build_read(0x00, n, 0, hdr) == FPGA_SPI_OK);
        CHECK(total == 4u + 4u*n + 1u);
        for (i = 0u; i < n; i++) {
            w[i] = 0xA5A50000u ^ (uint32_t)i ^ ((uint32_t)n << 8);
        }
        memset(rx, 0, sizeof(rx));
        for (i = 0u; i < n; i++) {
            rx[4 + 4*i + 0] = (uint8_t)(w[i] >> 24);
            rx[4 + 4*i + 1] = (uint8_t)(w[i] >> 16);
            rx[4 + 4*i + 2] = (uint8_t)(w[i] >> 8);
            rx[4 + 4*i + 3] = (uint8_t)w[i];
        }
        rx[total - 1u] = fpga_spi_crc8(rx + 4, 4u*n);
        CHECK(fpga_spi_parse_read(rx, total, got, n) == FPGA_SPI_OK);
        CHECK(memcmp(got, w, 4u*n) == 0);
    }
    printf("  read round-trip n=1..16 (payload CRC): ok\n");
}

static void test_crc_rejection(void)
{
    uint8_t rx[4 + 16 + 1];
    uint32_t got[4];
    size_t total = fpga_spi_read_total(4);
    unsigned i;

    memset(rx, 0, sizeof(rx));
    for (i = 0u; i < 16u; i++) {
        rx[4 + i] = (uint8_t)(i * 7u + 3u);
    }
    rx[total - 1u] = fpga_spi_crc8(rx + 4, 16);
    CHECK(fpga_spi_parse_read(rx, total, got, 4) == FPGA_SPI_OK);

    rx[9] ^= 0x01u;                       /* corrupt one payload bit */
    CHECK(fpga_spi_parse_read(rx, total, got, 4) == FPGA_SPI_ERR_CRC);
    rx[9] ^= 0x01u;
    rx[total - 1u] ^= 0x80u;              /* corrupt the trailer */
    CHECK(fpga_spi_parse_read(rx, total, got, 4) == FPGA_SPI_ERR_CRC);

    memset(rx, 0, sizeof(rx));            /* slave error marker: all 0xFF */
    memset(rx + 4, 0xFF, 16);
    rx[total - 1u] = 0xFFu;
    CHECK(fpga_spi_parse_read(rx, total, got, 4) == FPGA_SPI_ERR_SLAVE);

    rx[1] = 0xA5u;                        /* nonzero MISO header byte */
    CHECK(fpga_spi_parse_read(rx, total, got, 4) == FPGA_SPI_ERR_PROTO);
    CHECK(fpga_spi_parse_read(rx, total - 1u, got, 4) == FPGA_SPI_ERR_LENGTH);
    CHECK(fpga_spi_parse_read(rx, total + 1u, got, 4) == FPGA_SPI_ERR_LENGTH);
    printf("  CRC rejection + slave error marker + length/proto: ok\n");
}

static void test_arg_validation(void)
{
    uint8_t f[FPGA_SPI_MAX_FRAME];
    uint8_t small[8];
    uint8_t hdr[4];
    uint32_t w[FPGA_SPI_MAX_WORDS];
    size_t n = 0;
    unsigned i;

    for (i = 0u; i < FPGA_SPI_MAX_WORDS; i++) {
        w[i] = 0x12340000u + (uint32_t)i;
    }
    /* max burst: 16 words to regs 0..15 */
    CHECK(fpga_spi_build_write(0x00, w, 16, 1, f, sizeof(f), &n) == FPGA_SPI_OK);
    CHECK(n == 68);
    CHECK((f[0] & FPGA_SPI_CMD_BURST) != 0 && (f[0] & FPGA_SPI_CMD_COMMIT) != 0);
    CHECK(f[2] == 64);
    /* illegal nwords / address ranges / flag combos */
    CHECK(fpga_spi_build_write(0x00, w, 0, 0, f, sizeof(f), &n) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_write(0x00, w, 17, 0, f, sizeof(f), &n) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_write(30, w, 4, 0, f, sizeof(f), &n) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_write(0x80, w, 2, 0, f, sizeof(f), &n) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_write(0x80, w, 1, 1, f, sizeof(f), &n) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_write(0x00, w, 1, 0, f, 7, &n) == FPGA_SPI_ERR_BOUNDS);
    CHECK(fpga_spi_build_write(0x00, NULL, 1, 0, f, sizeof(f), &n) == FPGA_SPI_ERR_NULL);
    CHECK(fpga_spi_build_write(0x00, w, 1, 0, NULL, sizeof(f), &n) == FPGA_SPI_ERR_NULL);
    CHECK(fpga_spi_build_write(0x00, w, 1, 0, f, sizeof(f), NULL) == FPGA_SPI_ERR_NULL);
    CHECK(fpga_spi_build_write(0x00, w, 1, 0, small, sizeof(small), &n) == FPGA_SPI_OK);
    CHECK(fpga_spi_build_read(0x00, 0, 0, hdr) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_read(0x00, 17, 0, hdr) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_read(30, 4, 0, hdr) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_read(0x80, 1, 1, hdr) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_read(0x80, 2, 0, hdr) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_read(0x00, 1, 0, NULL) == FPGA_SPI_ERR_NULL);
    CHECK(fpga_spi_parse_read(NULL, 9, w, 1) == FPGA_SPI_ERR_NULL);
    CHECK(fpga_spi_parse_read(f, 9, NULL, 1) == FPGA_SPI_ERR_NULL);
    CHECK(fpga_spi_parse_read(f, 9, w, 0) == FPGA_SPI_ERR_ARG);
    printf("  argument validation (18 cases): ok\n");
}

static void test_bank_depth_ex(void)
{
    uint8_t f[FPGA_SPI_MAX_FRAME];
    uint8_t hdr[4];
    uint32_t w[FPGA_SPI_MAX_WORDS];
    size_t n = 0;
    unsigned i;

    for (i = 0u; i < FPGA_SPI_MAX_WORDS; i++) {
        w[i] = 0x55000000u + (uint32_t)i;
    }

    /* 32-word bank: regs 16..31 exact fit; 17..32 rejected */
    CHECK(fpga_spi_build_write_ex(16u, w, 16u, 1u, FPGA_SPI_REG_NUM_REGS,
                                  f, sizeof(f), &n) == FPGA_SPI_OK);
    CHECK(fpga_spi_build_write_ex(17u, w, 16u, 0u, FPGA_SPI_REG_NUM_REGS,
                                  f, sizeof(f), &n) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_read_ex(31u, 1u, 0u, FPGA_SPI_REG_NUM_REGS, hdr) == FPGA_SPI_OK);
    CHECK(fpga_spi_build_read_ex(32u, 1u, 0u, FPGA_SPI_REG_NUM_REGS, hdr) == FPGA_SPI_ERR_ARG);

    /* 64-word bank: regs 48..63 exact fit; 49..64 rejected */
    CHECK(fpga_spi_build_write_ex(48u, w, 16u, 1u, FPGA_SPI_REG_NUM_REGS_64,
                                  f, sizeof(f), &n) == FPGA_SPI_OK);
    CHECK(fpga_spi_build_write_ex(49u, w, 16u, 0u, FPGA_SPI_REG_NUM_REGS_64,
                                  f, sizeof(f), &n) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_read_ex(63u, 1u, 1u, FPGA_SPI_REG_NUM_REGS_64, hdr) == FPGA_SPI_OK);
    CHECK(fpga_spi_build_read_ex(64u, 1u, 0u, FPGA_SPI_REG_NUM_REGS_64, hdr) == FPGA_SPI_ERR_ARG);

    /* Bridge space 0x86..0xFF single-word read allowed on both depths */
    CHECK(fpga_spi_build_read_ex(0x86u, 1u, 0u, FPGA_SPI_REG_NUM_REGS, hdr) == FPGA_SPI_OK);
    CHECK(fpga_spi_build_read_ex(0xFFu, 1u, 0u, FPGA_SPI_REG_NUM_REGS_64, hdr) == FPGA_SPI_OK);
    CHECK(fpga_spi_build_read_ex(0x90u, 2u, 0u, FPGA_SPI_REG_NUM_REGS_64, hdr) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_read_ex(0x90u, 1u, 1u, FPGA_SPI_REG_NUM_REGS_64, hdr) == FPGA_SPI_ERR_ARG);

    /* Only 32 and 64 are valid bank_regs values */
    CHECK(fpga_spi_build_write_ex(0u, w, 1u, 0u, 0u, f, sizeof(f), &n) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_write_ex(0u, w, 1u, 0u, 16u, f, sizeof(f), &n) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_write_ex(0u, w, 1u, 0u, 48u, f, sizeof(f), &n) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_write_ex(0u, w, 1u, 0u, 128u, f, sizeof(f), &n) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_read_ex(0u, 1u, 0u, 48u, hdr) == FPGA_SPI_ERR_ARG);
    CHECK(fpga_spi_build_read_ex(0x86u, 1u, 0u, 128u, hdr) == FPGA_SPI_ERR_ARG);
    printf("  bank_regs *_ex (32/64 exact, invalid rejected, 0x86..0xFF): ok\n");
}

int main(void)
{
    test_crc8();
    test_golden_vectors();
    test_read_roundtrip();
    test_crc_rejection();
    test_arg_validation();
    test_bank_depth_ex();
    printf("TEST_FPGA_CTRL_SPI: PASS\n");
    return 0;
}
