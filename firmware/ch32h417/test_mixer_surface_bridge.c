/*
 * test_mixer_surface_bridge.c - End-to-end host C99 test:
 *   External Control Surface (SURF v1 UDP) -> dsp_ctrl_graph ->
 *   dsp_fpga_lower (m3a_system_top LO/HI descriptors) -> mixer_ctrl_app SPI2 FSM.
 *
 * Build:
 *   gcc -std=c99 -Wall -Wextra -Werror -O2 \
 *     firmware/ch32h417/fpga_ctrl_spi.c firmware/ch32h417/ctrl_surface_map.c \
 *     firmware/ch32h417/stack_dfac.c firmware/ch32h417/ctrl_dfac_bridge.c \
 *     firmware/ch32h417/aes67_sdp_sap.c firmware/ch32h417/mixer_ctrl_app.c \
 *     firmware/ch32h417/dsp_ctrl_graph.c firmware/ch32h417/dsp_fpga_lower.c \
 *     firmware/ch32h417/mixer_surface_bridge.c \
 *     firmware/ch32h417/test_mixer_surface_bridge.c \
 *     -o build/test_mixer_surface_bridge -lm
 *
 * Prints "TEST_MIXER_SURFACE_BRIDGE: PASS" only if every assertion passes.
 */
#include "mixer_surface_bridge.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("TEST_MIXER_SURFACE_BRIDGE: FAIL %s:%d: %s\n", __FILE__,  \
                   __LINE__, #cond);                                         \
            exit(1);                                                         \
        }                                                                    \
    } while (0)

typedef struct {
    uint32_t now_ms;
    uint32_t regbank[FPGA_SPI_REG_NUM_REGS_64];
    unsigned wide;
    unsigned wrong_epoch;
    uint32_t reg_epoch;
    uint32_t spi_commits;
    uint8_t  last_udp[DCG_SURF_MAX_FRAME];
    size_t   last_udp_len;
    uint32_t udp_tx_count;
} fake_hw_t;

static uint32_t fake_now_ms(void *user)
{
    return ((fake_hw_t *)user)->now_ms;
}

static int fake_udp_send(void *user, uint32_t dst_ip, uint16_t dst_port,
                         uint8_t dst_unit, const uint8_t *data, size_t len)
{
    fake_hw_t *hw = (fake_hw_t *)user;
    (void)dst_ip; (void)dst_port; (void)dst_unit;
    if (len <= sizeof(hw->last_udp)) {
        memcpy(hw->last_udp, data, len);
        hw->last_udp_len = len;
    }
    hw->udp_tx_count++;
    return dst_ip == 0u ? -1 : 0;
}

static int fake_spi_xfer(void *user, const uint8_t *tx, uint8_t *rx, size_t len)
{
    fake_hw_t *hw = (fake_hw_t *)user;
    uint8_t cmd = tx[0];
    uint8_t addr = tx[1];
    uint8_t blen = tx[2];
    uint8_t nwords = (uint8_t)(blen / 4u);
    uint8_t i;

#ifdef SURF_RTL_TRACE
    if (!(cmd & FPGA_SPI_CMD_READ) || (hw->wide && addr != FPGA_SPI_REG_STATUS)) {
        if (addr == FPGA_SPI_REG_ACTIVE_EPOCH) puts("WAITFRAMES 5");
        for (size_t k = 0; k < len; ++k) printf("%02x", tx[k]);
        putchar('\n');
    }
#endif
    if ((cmd & FPGA_SPI_CMD_READ) != 0u) {
        uint32_t val = 0;
        if (addr == DFL_SPI_REG_TOP_CAPS) val = 0x04022020u;
        if (addr == DFL_SPI_REG_TOP_PDC_CAPS) val = 0x01400010u;
        if (addr == DFL_SPI_REG_DESC_CAPS && hw->wide) val = 0x70fu;
        if (addr == DFL_SPI_REG_PATCH_CAPS) val = 0x04040220u;
        if (addr == FPGA_SPI_REG_ACTIVE_EPOCH) val = hw->reg_epoch ^ hw->wrong_epoch;
        memset(rx, 0, len);
        for (i = 0; i < 4; ++i) rx[4+i] = (uint8_t)(val >> (24u - 8u*i));
        rx[len - 1u] = fpga_spi_crc8(&rx[4], blen);
        return 0;
    }

    /* Verify write CRC-8 */
    CHECK(tx[len - 1u] == fpga_spi_crc8(tx, len - 1u));
    if (addr == FPGA_SPI_REG_EPOCH && nwords == 1u) {
        hw->reg_epoch = ((uint32_t)tx[3] << 24) | ((uint32_t)tx[4] << 16) |
                        ((uint32_t)tx[5] << 8)  | (uint32_t)tx[6];
    } else if (addr == FPGA_SPI_REG_COMMIT) {
        hw->spi_commits++;
    } else if (addr < FPGA_SPI_REG_NUM_REGS_64) {
        for (i = 0u; i < nwords; i++) {
            const uint8_t *w = &tx[3u + 4u * i];
            hw->regbank[addr + i] = ((uint32_t)w[0] << 24) | ((uint32_t)w[1] << 16) |
                                    ((uint32_t)w[2] << 8)  | (uint32_t)w[3];
        }
        if ((cmd & FPGA_SPI_CMD_COMMIT) != 0u) {
            hw->spi_commits++;
        }
    }
    return 0;
}

static void pump_spi(mixer_ctrl_app_t *app, fake_hw_t *hw, int ticks)
{
    int i;
    for (i = 0; i < ticks; i++) {
        hw->now_ms += 10u;
        mixer_ctrl_tick(app);
    }
}

int main(int argc, char **argv)
{
    fake_hw_t hw;
    mixer_ctrl_config_t cfg;
    mixer_ctrl_transport_t tr;
    mixer_ctrl_app_t app;
    mixer_surface_bridge_t msb;
    dcg_caps_t v1 = dcg_caps_v1_pilot();
    uint8_t frame[DCG_SURF_MAX_FRAME];
    size_t flen = 0u;
    dcg_surf_hdr_t hdr;

    memset(&hw, 0, sizeof(hw));
    mixer_ctrl_config_default(&cfg, 1u);
    cfg.spi_coalesce_ms = 0u;
    tr.user = &hw;
    tr.spi_xfer = fake_spi_xfer;
    tr.udp_send = fake_udp_send;
    tr.now_ms = fake_now_ms;

    if (argc == 2 && strcmp(argv[1], "wide") == 0) {
        uint32_t pair[2] = {0};
        cfg.spi_bank_words = FPGA_SPI_REG_NUM_REGS_64;
        CHECK(mixer_ctrl_init(&app, &cfg, &tr, NULL, NULL) == MCA_OK);
        CHECK(msb_probe_console(&msb, &app, MSB_DEFAULT_SURF_UDP_PORT, 48000u) == DCG_ERR_ARG);
        hw.wide = 1;
        hw.regbank[62] = 0x8000003fu;
        CHECK(msb_probe_console(&msb, &app, MSB_DEFAULT_SURF_UDP_PORT, 48000u) == DCG_OK);
        CHECK(msb.desc_base == 7u && msb.graph.caps.strip_count == 32u);
        CHECK(mixer_ctrl_spi_stage_pair(&app, 0u, pair) == MCA_ERR_BUSY);
        CHECK(dcg_surf_encode_route(1u, msb.graph.scene_epoch, 31u, DCG_MAX_STRIPS + 17u,
                                    DCG_Q230_UNITY, frame, sizeof(frame), &flen) == DCG_OK);
        CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
        CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);
        pump_spi(&app, &hw, 16);
        CHECK(hw.regbank[62] == 0u && hw.spi_commits == 1u);
        CHECK(hw.regbank[7] == DCG_Q230_UNITY && hw.regbank[8] == 0x8c01e058u);
        CHECK(app.stat_spi_commits == 1u && app.spi.committed_epoch == 2u);
        CHECK(dcg_surf_encode_param(2u, msb.graph.scene_epoch, 0x0205u,
                                    CSM_SCOPE_CHANNEL_STRIP, 32u, 0u, 1,
                                    frame, sizeof(frame), &flen) == DCG_OK);
        CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
        CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);
        pump_spi(&app, &hw, 16);
        CHECK(hw.regbank[7] == UINT32_C(0x80000000) && app.spi.committed_epoch == 3u);
#ifdef SURF_RTL_TRACE
        puts("ASSERT_WIDE_BYPASS");
#else
        hw.wrong_epoch = 1;
        CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
        pump_spi(&app, &hw, 32);
        CHECK(app.spi.state == MCA_SPI_FAULT && app.spi.committed_epoch == 3u);
        CHECK(app.stat_spi_commits == 2u);
#endif
#ifdef SURF_RTL_TRACE
        CHECK(dcg_surf_encode_param(3u, msb.graph.scene_epoch, 0x0401u,
                                    CSM_SCOPE_CHANNEL_STRIP, 32u, 0u, 30000,
                                    frame, sizeof(frame), &flen) == DCG_OK);
        CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
        CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);
        pump_spi(&app, &hw, 16);
        puts("WAITFRAMES 22");
        CHECK(dcg_surf_encode_param(4u, msb.graph.scene_epoch, 0x0403u,
                                    CSM_SCOPE_MATRIX, 1u, 0u, 1,
                                    frame, sizeof(frame), &flen) == DCG_OK);
        CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
        CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_ERR_ARG);
        msb_arm_ping(&msb, 1);
        CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
        CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);
        pump_spi(&app, &hw, 16);
        CHECK(!msb.ping_armed && app.spi.committed_epoch == 5u);
        CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
        CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_ERR_ARG);
        puts("ASSERT_SURF_PING");
        CHECK(msb_scene_store(&msb, 0u) == DCG_OK);
        const uint16_t commands[][4] = {
            {0x501, CSM_SCOPE_CHANNEL_STRIP, 32, 0x0305}, /* out of range */
            {0x501, CSM_SCOPE_CHANNEL_STRIP, 32, 0x0304},
            {0x502, CSM_SCOPE_MATRIX, 4, 16},
            {0x502, CSM_SCOPE_OUTPUT, 16, 0x0102},
            {0x502, CSM_SCOPE_OUTPUT, 16, 0x0204},
            {0x502, CSM_SCOPE_OUTPUT, 16, 0x0304},
            {0x504, CSM_SCOPE_CHANNEL_STRIP, 32, 0},
        };
        for (unsigned i = 0; i < sizeof(commands)/sizeof(commands[0]); ++i) {
            const uint16_t *c = commands[i];
            CHECK(dcg_surf_encode_param(5u+i, msb.graph.scene_epoch, c[0], c[1], c[2],
                                        0u, c[3], frame, sizeof(frame), &flen) == DCG_OK);
            CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
            CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == (i ? DCG_OK : DCG_ERR_ARG));
            pump_spi(&app, &hw, 16);
            CHECK(app.spi.committed_epoch == 5u+i);
        }
        puts("ASSERT_PATCH");
        CHECK(msb_surf_encode_scene_recall(12u, msb.graph.scene_epoch, 0u, 0u,
                                         frame, sizeof(frame), &flen) == DCG_OK);
        CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
        CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);
        pump_spi(&app, &hw, 16);
        puts("ASSERT_RELEASE");
        const dcg_block_t chain[] = {{DCG_BLK_EQ, 0}, {DCG_BLK_COMP, 0}, {DCG_BLK_DELAY, 0}};
        for (uint8_t len = 2; len <= 3; ++len) {
            CHECK(dcg_surf_encode_strip_chain(11u+len, msb.graph.scene_epoch, 31u,
                                             chain, len, frame, sizeof(frame), &flen) == DCG_OK);
            CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
            CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);
            pump_spi(&app, &hw, 16);
            puts(len == 2 ? "ASSERT_DELAY_OFF" : "ASSERT_DELAY_ON");
        }
        CHECK(dcg_surf_encode_param(15u, msb.graph.scene_epoch, 0x0301u,
                                    CSM_SCOPE_MAIN, 1u, 0u, -160000,
                                    frame, sizeof(frame), &flen) == DCG_OK);
        CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
        CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);
        pump_spi(&app, &hw, 24);
        CHECK(msb.dsp.main.comp[0] == -160000);
        puts("ASSERT_STEREO_MAIN");
        CHECK(dcg_surf_encode_param(16u, msb.graph.scene_epoch, 0x0309u,
                                    CSM_SCOPE_MAIN, 1u, 0u, 1,
                                    frame, sizeof(frame), &flen) == DCG_OK);
        CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
        CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);
        pump_spi(&app, &hw, 24);
        puts("ASSERT_STEREO_THRU");
#endif
        return 0;
    }
    CHECK(mixer_ctrl_init(&app, &cfg, &tr, NULL, NULL) == MCA_OK);
    CHECK(msb_init_console(&msb, &app, &v1, MSB_DEFAULT_SURF_UDP_PORT, 48000u, 2u, 4u) == DCG_OK);

    /* 1. Surface HELLO -> CAPS reply over UDP */
    CHECK(dcg_surf_encode_hello(1u, 0x0007u, frame, sizeof(frame), &flen) == DCG_OK);
    CHECK(msb_rx_udp(&msb, 0xC0A8010Au, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
    CHECK(dcg_surf_decode_header(hw.last_udp, hw.last_udp_len, &hdr) == DCG_OK);
    CHECK(hdr.msg_type == DCG_SURF_CAPS && hw.last_udp[DCG_SURF_HDR_BYTES] == 1u);

    /* 2. Surface ROUTE_SET (strip 2 -> bus 1 @ unity) -> lowered to m3a descriptors -> SPI2 commit */
    CHECK(dcg_surf_encode_route(2u, msb.graph.scene_epoch, 2u, DCG_MAX_STRIPS + 1u,
                                DCG_Q230_UNITY, frame, sizeof(frame), &flen) == DCG_OK);
    CHECK(msb_rx_udp(&msb, 0xC0A8010Au, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
    CHECK(dcg_surf_decode_header(hw.last_udp, hw.last_udp_len, &hdr) == DCG_OK);
    CHECK(hdr.msg_type == DCG_SURF_ACK_NACK && hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);

    pump_spi(&app, &hw, 8);
#ifdef SURF_RTL_TRACE
    puts("WAITFRAMES 6");
    puts("ASSERT_SURF_UNITY");
#endif
    CHECK(hw.spi_commits >= 1u);
    /* Descriptor 0 at DFL_M3A_DESC_BASE (reg 4..5) must be ROUTE_WE(src=2, dst=1, unity) */
    CHECK(hw.regbank[DFL_M3A_DESC_BASE + 0u] == DCG_Q230_UNITY);
    CHECK(((hw.regbank[DFL_M3A_DESC_BASE + 1u] >> 3) & 0x7u) == DFL_OP_ROUTE_WE);
    CHECK(((hw.regbank[DFL_M3A_DESC_BASE + 1u] >> 13) & 0xFu) == 2u); /* src=2 */
    CHECK(((hw.regbank[DFL_M3A_DESC_BASE + 1u] >> 6) & 0xFu) == 1u);  /* dst=1 */
    /* Descriptor 1 at reg 6..7 must be ROUTE_COMMIT */
    CHECK(((hw.regbank[DFL_M3A_DESC_BASE + 3u] >> 3) & 0x7u) == DFL_OP_ROUTE_COMMIT);

    /* 3. Save Scene 0, mute route, then Surface SCENE_RECALL(0) restores SPI2 regbank */
    CHECK(msb_scene_store(&msb, 0u) == DCG_OK);
    CHECK(dcg_surf_encode_route(20u, msb.graph.scene_epoch, 2u, DCG_MAX_STRIPS + 1u,
                                DCG_Q230_MUTE, frame, sizeof(frame), &flen) == DCG_OK);
    CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
    CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);
    pump_spi(&app, &hw, 16);
#ifdef SURF_RTL_TRACE
    puts("WAITFRAMES 6");
    puts("ASSERT_SURF_MUTE");
#endif
    CHECK(msb_surf_encode_scene_recall(3u, msb.graph.scene_epoch, 0u, 0u,
                                       frame, sizeof(frame), &flen) == DCG_OK);
    CHECK(msb_rx_udp(&msb, 0xC0A8010Au, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
    CHECK(dcg_surf_decode_header(hw.last_udp, hw.last_udp_len, &hdr) == DCG_OK);
    CHECK(hdr.msg_type == DCG_SURF_ACK_NACK && hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);
    CHECK(msb.graph.routes[2][DCG_MAX_STRIPS + 1u] == DCG_Q230_UNITY);
    CHECK(msb.stat_spi_lower_flushes == 3u);

    /* A busy queue must NACK without publishing the tentative epoch. */
    {
        uint16_t before = msb.graph.scene_epoch;
        CHECK(dcg_surf_encode_route(4u, before, 2u, DCG_MAX_STRIPS + 1u,
                                    DCG_Q230_MUTE, frame, sizeof(frame), &flen) == DCG_OK);
        CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
        CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_ERR_BOUNDS);
        CHECK(msb.graph.scene_epoch == before);
        CHECK(msb.graph.routes[2][DCG_MAX_STRIPS + 1u] == DCG_Q230_UNITY);
        pump_spi(&app, &hw, 16);
#ifdef SURF_RTL_TRACE
        puts("WAITFRAMES 6");
        puts("ASSERT_SURF_UNITY");
#endif
        CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
        CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);
        pump_spi(&app, &hw, 16);
#ifdef SURF_RTL_TRACE
        puts("WAITFRAMES 6");
        puts("ASSERT_SURF_MUTE");
#endif
        CHECK(hw.regbank[DFL_M3A_DESC_BASE] == DCG_Q230_MUTE);
        CHECK(((hw.regbank[DFL_M3A_DESC_BASE + 1u] >> 3) & 7u) == DFL_OP_ROUTE_WE);
        CHECK(((hw.regbank[DFL_M3A_DESC_BASE + 3u] >> 3) & 7u) == DFL_OP_ROUTE_COMMIT);
    }
    /* Empty image retires both stale pairs, including the commit opcode. */
    CHECK(msb_flush_routes_to_spi(&msb) == DCG_OK);
    pump_spi(&app, &hw, 16);
    for (unsigned i = 0; i < 4u; i++) CHECK(hw.regbank[DFL_M3A_DESC_BASE + i] == 0u);

    /* Fourteen writes plus commit do not fit in the legacy bank. */
    {
        uint16_t before = msb.graph.scene_epoch;
        CHECK(msb_scene_store(&msb, 1u) == DCG_OK);
        for (unsigned i = 0; i < 14u; i++)
            msb.scenes[1].routes[i / 4u][DCG_MAX_STRIPS + i % 4u] = DCG_Q230_UNITY;
        CHECK(msb_surf_encode_scene_recall(5u, before, 0u, 1u,
                                          frame, sizeof(frame), &flen) == DCG_OK);
        CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
        CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_ERR_PROTO);
        CHECK(msb.graph.scene_epoch == before && app.spi.dirty_mask == 0u);
        CHECK(msb_surf_encode_scene_recall(5u, before, 1u, 0u,
                                          frame, sizeof(frame), &flen) == DCG_OK);
        CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
        CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_ERR_BOUNDS);
        CHECK(msb.graph.scene_epoch == before && app.spi.dirty_mask == 0u);
        CHECK(!app.spi.epoch_dirty && !app.spi.explicit_commit_pending);
    }

    /* Scope, index and band follow the one-based metadata API. */
    CHECK(msb_scene_store(&msb, 2u) == DCG_OK);
    CHECK(dcg_surf_encode_param(7u, msb.graph.scene_epoch, 0x0201u,
                                CSM_SCOPE_CHANNEL_STRIP, 1u, 1u, DFL_FTYPE_HPF,
                                frame, sizeof(frame), &flen) == DCG_OK);
    CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
    CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);
    pump_spi(&app, &hw, 16);
    CHECK(msb.dsp.strip[0].eq[0][0] == DFL_FTYPE_HPF);
#ifdef SURF_RTL_TRACE
    puts("WAITFRAMES 8");
    puts("ASSERT_SURF_HPF");
#endif
    CHECK(msb_surf_encode_scene_recall(8u, msb.graph.scene_epoch, 2u, 0u,
                                       frame, sizeof(frame), &flen) == DCG_OK);
    CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
    CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);
    pump_spi(&app, &hw, 16);
    CHECK(msb.dsp.strip[0].eq[0][0] == DFL_FTYPE_BELL);
#ifdef SURF_RTL_TRACE
    puts("WAITFRAMES 8");
    puts("ASSERT_SURF_BELL");
#endif
    CHECK(dcg_surf_encode_param(9u, msb.graph.scene_epoch, 0x0308u,
                                CSM_SCOPE_MIX_BUS, 1u, 0u, DFL_DET_RMS,
                                frame, sizeof(frame), &flen) == DCG_OK);
    CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
    CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);
    pump_spi(&app, &hw, 16);
#ifdef SURF_RTL_TRACE
    puts("WAITFRAMES 8");
    puts("ASSERT_SURF_RMS");
#endif
    int32_t old_main = msb.dsp.main.comp[0];
    CHECK(dcg_surf_encode_param(10u, msb.graph.scene_epoch, 0x0301u,
                                CSM_SCOPE_MAIN, 1u, 0u, -160000,
                                frame, sizeof(frame), &flen) == DCG_OK);
    CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
    /* A stereo edit takes 18 descriptors. The legacy 14-pair bank must
     * not update only the left channel. The wide trace checks both lanes. */
    CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_ERR_BOUNDS);
    CHECK(msb.dsp.main.comp[0] == old_main && !app.spi.dirty_mask);
    CHECK(dcg_surf_encode_param(11u, msb.graph.scene_epoch, 0x0301u,
                                CSM_SCOPE_MATRIX, 1u, 0u, -160000,
                                frame, sizeof(frame), &flen) == DCG_OK);
    CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
    CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_ERR_ARG);
    CHECK(!app.spi.dirty_mask);

    CHECK(msb_scene_store(&msb, 3u) == DCG_OK);
    CHECK(dcg_surf_encode_route(12u, msb.graph.scene_epoch, DCG_MAX_STRIPS + 1u,
                                MSB_MAIN_BASE, DCG_Q230_UNITY, frame, sizeof(frame), &flen) == DCG_OK);
    CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
    CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);
    pump_spi(&app, &hw, 16);
    CHECK(dcg_surf_encode_route(13u, msb.graph.scene_epoch, MSB_MAIN_BASE,
                                MSB_MATRIX_BASE + 2u, DCG_Q230_UNITY, frame, sizeof(frame), &flen) == DCG_OK);
    CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
    CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);
    pump_spi(&app, &hw, 16);
#ifdef SURF_RTL_TRACE
    puts("WAITFRAMES 8");
    puts("ASSERT_DOWNSTREAM_ON");
#endif
    CHECK(msb_surf_encode_scene_recall(14u, msb.graph.scene_epoch, 3u, 0u,
                                       frame, sizeof(frame), &flen) == DCG_OK);
    CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_OK);
    CHECK(hw.last_udp[DCG_SURF_HDR_BYTES + 4u] == DCG_OK);
    pump_spi(&app, &hw, 16);
#ifdef SURF_RTL_TRACE
    puts("WAITFRAMES 8");
    puts("ASSERT_DOWNSTREAM_OFF");
#endif
    CHECK(dcg_surf_encode_hello(6u, 7u, frame, sizeof(frame), &flen) == DCG_OK);
    CHECK(msb_rx_udp(&msb, 0u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_ERR_PROTO);
    app.transport.udp_send = NULL;
    CHECK(msb_rx_udp(&msb, 1u, MSB_DEFAULT_SURF_UDP_PORT, frame, flen) == DCG_ERR_NULL);

#ifdef SURF_RTL_TRACE
    puts("WAITFRAMES 6");
    puts("ASSERT_SURF_MUTE");
#else
    printf("TEST_MIXER_SURFACE_BRIDGE: PASS\n");
#endif
    return 0;
}
