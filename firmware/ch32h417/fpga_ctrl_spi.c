/*
 * fpga_ctrl_spi.c - CH32H417 SPI2 frame client for the FPGA spi_ctrl_bridge.
 *
 * Pure portable C99 (see fpga_ctrl_spi.h). Bit-for-bit peer of
 * fpga/rtl/spi_ctrl_bridge.sv; golden wire vectors are shared with
 * fpga/sim/tb_spi_ctrl_bridge.sv.
 *
 * Build (host test):
 *   gcc -std=c99 -Wall -Wextra -Werror -O2 \
 *     firmware/ch32h417/fpga_ctrl_spi.c firmware/ch32h417/test_fpga_ctrl_spi.c \
 *     -o build/test_fpga_ctrl_spi
 */
#include "fpga_ctrl_spi.h"

/* ------------------------------------------------------------------ */
/* CRC-8 (poly 0x07, init 0x00, no reflect, xorout 0x00)               */
/* ------------------------------------------------------------------ */
uint8_t fpga_spi_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00u;
    size_t i;
    unsigned b;

    if (data == NULL) {
        return 0x00u;
    }
    for (i = 0u; i < len; i++) {
        crc ^= data[i];
        for (b = 0u; b < 8u; b++) {
            crc = (crc & 0x80u) ? (uint8_t)((uint8_t)(crc << 1) ^ 0x07u)
                                : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/* ------------------------------------------------------------------ */
/* Argument legality (mirrors frame_ok_fn() in the RTL)                */
/* ------------------------------------------------------------------ */
static fpga_spi_status_t check_addr_nwords(uint8_t addr, uint8_t nwords,
                                           uint8_t is_read, uint8_t commit,
                                           uint8_t shadow, uint8_t bank_regs)
{
    if (bank_regs != FPGA_SPI_REG_NUM_REGS &&
        bank_regs != FPGA_SPI_REG_NUM_REGS_64) {
        return FPGA_SPI_ERR_ARG;
    }
    if (nwords == 0u || nwords > FPGA_SPI_MAX_WORDS) {
        return FPGA_SPI_ERR_ARG;
    }
    if (addr < FPGA_SPI_ADDR_BRIDGE) {
        if ((unsigned)addr + (unsigned)nwords > (unsigned)bank_regs) {
            return FPGA_SPI_ERR_ARG;   /* no silent address aliasing */
        }
        if (!is_read && shadow) {
            return FPGA_SPI_ERR_ARG;   /* shadow select: reads only */
        }
        if (is_read && commit) {
            return FPGA_SPI_ERR_ARG;   /* commit: writes only */
        }
    } else {
        if (nwords != 1u || commit != 0u || shadow != 0u) {
            return FPGA_SPI_ERR_ARG;   /* bridge space: single word, no flags */
        }
    }
    return FPGA_SPI_OK;
}

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

static uint32_t get_u32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

/* ------------------------------------------------------------------ */
/* Frame builders / parser                                             */
/* ------------------------------------------------------------------ */
fpga_spi_status_t fpga_spi_build_write_ex(uint8_t addr, const uint32_t *words,
                                          uint8_t nwords, uint8_t commit,
                                          uint8_t bank_regs,
                                          uint8_t *out, size_t out_cap,
                                          size_t *out_len)
{
    fpga_spi_status_t st;
    size_t need;
    uint8_t cmd;
    uint8_t i;

    if (words == NULL || out == NULL || out_len == NULL) {
        return FPGA_SPI_ERR_NULL;
    }
    st = check_addr_nwords(addr, nwords, 0u, commit, 0u, bank_regs);
    if (st != FPGA_SPI_OK) {
        return st;
    }
    need = FPGA_SPI_HDR_BYTES + 4u * (size_t)nwords + FPGA_SPI_CRC_BYTES;
    if (out_cap < need) {
        return FPGA_SPI_ERR_BOUNDS;
    }
    cmd = (uint8_t)((nwords > 1u ? FPGA_SPI_CMD_BURST : 0u) |
                    (commit != 0u ? FPGA_SPI_CMD_COMMIT : 0u));
    out[0] = cmd;
    out[1] = addr;
    out[2] = (uint8_t)(4u * nwords);
    for (i = 0u; i < nwords; i++) {
        put_u32(out + FPGA_SPI_HDR_BYTES + 4u * (size_t)i, words[i]);
    }
    out[need - 1u] = fpga_spi_crc8(out, need - 1u);
    *out_len = need;
    return FPGA_SPI_OK;
}

fpga_spi_status_t fpga_spi_build_read_ex(uint8_t addr, uint8_t nwords,
                                         uint8_t shadow, uint8_t bank_regs,
                                         uint8_t out[4])
{
    fpga_spi_status_t st;
    uint8_t cmd;

    if (out == NULL) {
        return FPGA_SPI_ERR_NULL;
    }
    st = check_addr_nwords(addr, nwords, 1u, 0u, shadow, bank_regs);
    if (st != FPGA_SPI_OK) {
        return st;
    }
    cmd = (uint8_t)(FPGA_SPI_CMD_READ |
                    (nwords > 1u ? FPGA_SPI_CMD_BURST : 0u) |
                    (shadow != 0u ? FPGA_SPI_CMD_SHADOW : 0u));
    out[0] = cmd;
    out[1] = addr;
    out[2] = (uint8_t)(4u * nwords);
    out[3] = fpga_spi_crc8(out, 3u);
    return FPGA_SPI_OK;
}

fpga_spi_status_t fpga_spi_build_write(uint8_t addr, const uint32_t *words,
                                       uint8_t nwords, uint8_t commit,
                                       uint8_t *out, size_t out_cap,
                                       size_t *out_len)
{
    return fpga_spi_build_write_ex(addr, words, nwords, commit,
                                   FPGA_SPI_REG_NUM_REGS, out, out_cap, out_len);
}

fpga_spi_status_t fpga_spi_build_read(uint8_t addr, uint8_t nwords,
                                      uint8_t shadow, uint8_t out[4])
{
    return fpga_spi_build_read_ex(addr, nwords, shadow,
                                  FPGA_SPI_REG_NUM_REGS, out);
}

size_t fpga_spi_read_total(uint8_t nwords)
{
    return 4u + 4u * (size_t)nwords + 1u;
}

fpga_spi_status_t fpga_spi_parse_read(const uint8_t *rx, size_t rx_len,
                                      uint32_t *words, uint8_t nwords)
{
    size_t need;
    size_t pay;
    size_t i;
    uint8_t crc;
    int all_ff;

    if (rx == NULL || words == NULL) {
        return FPGA_SPI_ERR_NULL;
    }
    if (nwords == 0u || nwords > FPGA_SPI_MAX_WORDS) {
        return FPGA_SPI_ERR_ARG;
    }
    need = fpga_spi_read_total(nwords);
    if (rx_len != need) {
        return FPGA_SPI_ERR_LENGTH;
    }
    for (i = 0u; i < 4u; i++) {
        if (rx[i] != 0x00u) {
            return FPGA_SPI_ERR_PROTO;   /* slave drives 0x00 in the header */
        }
    }
    pay = 4u * (size_t)nwords;
    all_ff = 1;
    for (i = 0u; i < pay; i++) {
        if (rx[4u + i] != 0xFFu) {
            all_ff = 0;
            break;
        }
    }
    if (all_ff && rx[need - 1u] == 0xFFu) {
        return FPGA_SPI_ERR_SLAVE;       /* device-reported header/CRC error */
    }
    crc = fpga_spi_crc8(rx + 4u, pay);
    if (crc != rx[need - 1u]) {
        return FPGA_SPI_ERR_CRC;
    }
    for (i = 0u; i < (size_t)nwords; i++) {
        words[i] = get_u32(rx + 4u + 4u * i);
    }
    return FPGA_SPI_OK;
}
