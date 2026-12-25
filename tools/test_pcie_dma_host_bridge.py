#!/usr/bin/env python3
"""Unit tests for tools/pcie_dma_host_bridge.py (GAP-11)."""
from __future__ import annotations

import subprocess
import sys
import unittest
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "tools"))

import pcie_dma_host_bridge as pcie  # noqa: E402
import pcie_insert_model as pim  # noqa: E402


class TestPcieDmaHostBridge(unittest.TestCase):
    def test_contract_zero_fallback(self):
        c = pcie.load_pcie_contract()
        self.assertEqual(c["fallback_count"], 0)
        self.assertEqual(c["B"], 8)
        self.assertEqual(c["L"], 20)
        self.assertEqual(c["R"], 4)
        self.assertEqual(c["N_CH"], 32)
        self.assertEqual(c["RING_SLOTS"], 16)

    def test_bar0_read_write_and_ro_protection(self):
        bar0 = pcie.Bar0Regs()
        bar0.write(pcie.BAR0_CTRL, 0x1)
        self.assertEqual(bar0.read(pcie.BAR0_CTRL), 0x1)
        bar0.write(pcie.BAR0_TX_RING_BASE_LO, 0xABCD0000)
        self.assertEqual(bar0.read(pcie.BAR0_TX_RING_BASE_LO), 0xABCD0000)
        bar0.write(pcie.BAR0_DOORBELL, 7)
        self.assertEqual(bar0.doorbell_pulses, 1)
        with self.assertRaises(PermissionError):
            bar0.write(pcie.BAR0_MISS_CNT, 0)
        with self.assertRaises(KeyError):
            bar0.read(0xFF)

    def test_float32_q123_edge_cases(self):
        # Exact endpoints & zero round-trip bit-exact with 0 LSB error.
        for q in (-pcie.DATA_MAX, -123456, -1, 0, 1, 123456, pcie.DATA_MAX):
            w = pcie.q123_to_dma_word(q)
            self.assertEqual(w & 0xFF, 0)
            self.assertEqual(pcie.dma_word_to_q123(w), q)
            f = pcie.dma_word_to_float32(w)
            w2, sat = pcie.float32_to_dma_word(f)
            self.assertFalse(sat)
            self.assertEqual(w2, w)

        # +1.0 and -1.0 exceed symmetric Q1.23 max (+/- (1 - 2^-23)) -> clamp + sat.
        w_pos, sat_pos = pcie.float32_to_dma_word(np.float32(1.0))
        self.assertTrue(sat_pos)
        self.assertEqual(pcie.dma_word_to_q123(w_pos), pcie.DATA_MAX)

        w_neg, sat_neg = pcie.float32_to_dma_word(np.float32(-1.0))
        self.assertTrue(sat_neg)
        self.assertEqual(pcie.dma_word_to_q123(w_neg), -pcie.DATA_MAX)

        # Overflow and non-finite values.
        w_ov, sat_ov = pcie.float32_to_dma_word(np.float32(2.5))
        self.assertTrue(sat_ov)
        self.assertEqual(pcie.dma_word_to_q123(w_ov), pcie.DATA_MAX)

        for bad in (np.float32("nan"), np.float32("inf"), np.float32("-inf")):
            w_bad, sat_bad = pcie.float32_to_dma_word(bad)
            self.assertTrue(sat_bad)
            self.assertEqual(w_bad, 0)

    def test_unity_passthrough_bit_exact_and_ring_wraparound(self):
        rng = np.random.default_rng(1234)
        n_blocks = 24  # > 16 ring slots -> exercises wraparound
        n_samples = n_blocks * pcie.B
        x = rng.uniform(-0.9, 0.9, size=(n_samples, pcie.N_CH))
        xq = pim.quantize_signal(x)

        res = pcie.run_host_loop(x)
        self.assertEqual(res.blocks_processed, n_blocks)
        self.assertEqual(res.blocks_wrapped, n_blocks - pcie.RING_SLOTS)
        self.assertEqual(res.bar0.doorbell_pulses, n_blocks)
        self.assertEqual(res.bar0.read(pcie.BAR0_MISS_CNT), 0)
        self.assertEqual(res.bar0.read(pcie.BAR0_RECOV_CNT), 0)
        self.assertEqual(res.bar0.read(pcie.BAR0_DISCARD_CNT), 0)
        self.assertTrue(np.all(res.oracle_result.y_q[: pcie.L] == 0))
        self.assertTrue(np.array_equal(res.oracle_result.y_q[pcie.L :], xq[: n_samples - pcie.L]))

    def test_missed_deadline_watchdog_crossfade_and_recovery(self):
        rng = np.random.default_rng(99)
        n_blocks = 12
        n_samples = n_blocks * pcie.B
        x = rng.uniform(-0.5, 0.5, size=(n_samples, pcie.N_CH))

        # Block 3 arrives at its playout boundary (8*3+20 = 44) -> late (strict < rule).
        # Block 4 is dropped (None). Block 5 returns on time -> TO_WET recovery.
        arrivals = {3: 8 * 3 + pcie.L, 4: None}
        res = pcie.run_host_loop(x, arrivals=arrivals)
        self.assertEqual(res.bar0.read(pcie.BAR0_MISS_CNT), 2)
        # Oracle late_blocks counts arrived-late blocks (b=3), not dropped (b=4, None).
        self.assertEqual(res.bar0.read(pcie.BAR0_DISCARD_CNT), 1)
        self.assertEqual(res.bar0.read(pcie.BAR0_RECOV_CNT), 1)
        self.assertEqual(res.bar0.read(pcie.BAR0_WD_STATUS), pim.WET)

        # Verify 4-sample TO_DRY fade starts at sample 44; state becomes DRY at k==R.
        b3_start = 8 * 3 + pcie.L
        self.assertEqual(
            list(res.oracle_result.state[b3_start : b3_start + pcie.R]),
            [pim.TO_DRY] * (pcie.R - 1) + [pim.DRY],
        )
        self.assertEqual(int(res.oracle_result.a_q[b3_start + pcie.R - 1]), pim.UNITY_Q)

        # Verify 4-sample TO_WET recovery starts at block 5 boundary (8*5+20 = 60).
        b5_start = 8 * 5 + pcie.L
        self.assertEqual(
            list(res.oracle_result.state[b5_start : b5_start + pcie.R]),
            [pim.TO_WET] * (pcie.R - 1) + [pim.WET],
        )
        self.assertEqual(int(res.oracle_result.a_q[b5_start + pcie.R - 1]), 0)

    def test_host_overdrive_sets_sat_flag(self):
        n_samples = 8 * pcie.B
        x = np.full((n_samples, pcie.N_CH), 0.75, dtype=float)
        res = pcie.run_host_loop(x, vst3_fn=lambda blk, _b: blk * np.float32(2.0))
        self.assertTrue(np.all(res.host_rx_sat))
        self.assertGreater(res.oracle_result.rx_sat_events, 0)
        self.assertTrue(np.all(res.oracle_result.y_q[pcie.L :] == pcie.DATA_MAX))

    def test_bar0_map_zero_fallback_and_new_ro_regs(self):
        meta = pcie.load_bar0_map()
        self.assertEqual(meta["fallback_count"], 0)
        self.assertEqual(meta["resolved_by"], "ECO-004")
        self.assertEqual(meta["abi_version"], 0x41360100)
        self.assertEqual(meta["frame_magic"], 0xA601)

        bar0 = pcie.Bar0Regs()
        self.assertEqual(bar0.read(pcie.BAR0_ABI_VERSION), 0x41360100)
        self.assertEqual(bar0.read(pcie.BAR0_GEOMETRY), 0x14100820)
        for ro in (
            pcie.BAR0_WD_STATUS,
            pcie.BAR0_MISS_CNT,
            pcie.BAR0_RECOV_CNT,
            pcie.BAR0_DISCARD_CNT,
            pcie.BAR0_WD_FADE_Q,
            pcie.BAR0_TX_SEQ_LAST,
            pcie.BAR0_GEOMETRY,
            pcie.BAR0_ABI_VERSION,
            pcie.BAR0_SHIM_ERR_CNT,
        ):
            with self.assertRaises(PermissionError):
                bar0.write(ro, 0x12345678)

        bar0.set_telemetry(
            wd_status=2,
            miss_cnt=5,
            recov_cnt=2,
            discard_cnt=3,
            wd_fade_q=0x40000000,
            tx_seq_last=0x80000012,
            shim_err_cnt=0x00040007,
        )
        self.assertEqual(bar0.read(pcie.BAR0_WD_FADE_Q), 0x40000000)
        self.assertEqual(bar0.read(pcie.BAR0_TX_SEQ_LAST), 0x80000012)
        self.assertEqual(bar0.read(pcie.BAR0_SHIM_ERR_CNT), 0x00040007)

        bar0.write(pcie.BAR0_CTRL, pcie.BAR0_CTRL_ENABLE | pcie.BAR0_CTRL_CLR_COUNTERS)
        self.assertEqual(bar0.clear_pulses, 1)
        self.assertEqual(bar0.read(pcie.BAR0_CTRL), pcie.BAR0_CTRL_ENABLE)
        self.assertEqual(bar0.read(pcie.BAR0_MISS_CNT), 0)
        self.assertEqual(bar0.read(pcie.BAR0_RECOV_CNT), 0)
        self.assertEqual(bar0.read(pcie.BAR0_DISCARD_CNT), 0)
        self.assertEqual(bar0.read(pcie.BAR0_SHIM_ERR_CNT), 0)
        self.assertEqual(bar0.read(pcie.BAR0_TX_SEQ_LAST), 0)
        # Live watchdog status and fade word are not cleared by CLR_COUNTERS.
        self.assertEqual(bar0.read(pcie.BAR0_WD_STATUS), 2)
        self.assertEqual(bar0.read(pcie.BAR0_WD_FADE_Q), 0x40000000)

    def test_xdma_frame_pack_and_unpack(self):
        n_ch, b_smp = 4, 8
        slot = np.zeros((n_ch, b_smp), dtype=np.float32)
        slot[0, 0] = pcie.dma_word_to_float32(pcie.q123_to_dma_word(123456))
        slot[2, 5] = pcie.dma_word_to_float32(pcie.q123_to_dma_word(-654321))
        slot[3, 7] = np.float32(1.5)  # overdrive -> clamp + sat bit[0]

        words = pcie.pack_h2c_frame(slot, 0x00AB)
        self.assertEqual(len(words), 1 + n_ch * b_smp)
        self.assertEqual(words[0], 0xA60100AB)
        self.assertEqual(words[1 + 0 * b_smp + 0] & 0xFF, 0)
        self.assertEqual(words[1 + 3 * b_smp + 7] & 0xFF, 1)
        self.assertEqual(pcie.dma_word_to_q123(words[1 + 3 * b_smp + 7]), pcie.DATA_MAX)

        seq_out, unpacked = pcie.unpack_c2h_frame(words, n_ch=n_ch, block_samples=b_smp)
        self.assertEqual(seq_out, 0x00AB)
        self.assertEqual(unpacked[0, 0], slot[0, 0])
        self.assertEqual(unpacked[2, 5], slot[2, 5])
        self.assertEqual(pcie.float32_to_dma_word(unpacked[3, 7])[0], pcie.q123_to_dma_word(pcie.DATA_MAX))

        bad_magic = list(words)
        bad_magic[0] = 0xDEAD00AB
        with self.assertRaises(ValueError):
            pcie.unpack_c2h_frame(bad_magic, n_ch=n_ch, block_samples=b_smp)
        with self.assertRaises(ValueError):
            pcie.unpack_c2h_frame(words[:-1], n_ch=n_ch, block_samples=b_smp)

    def test_cli_selftest(self):
        script = str(REPO_ROOT / "tools" / "pcie_dma_host_bridge.py")
        r = subprocess.run(
            [sys.executable, script, "--self-test"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("PCIE_DMA_HOST_BRIDGE: PASS", r.stdout)


if __name__ == "__main__":
    unittest.main()
