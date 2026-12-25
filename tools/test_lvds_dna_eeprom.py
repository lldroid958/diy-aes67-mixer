#!/usr/bin/env python3
"""Unit tests for tools/lvds_dna_eeprom.py (GAP-19)."""
from __future__ import annotations

import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "tools"))

import lvds_dna_eeprom as dna  # noqa: E402


def _base_manifest(**overrides):
    m = {
        "proto_major": 1,
        "proto_minor": 0,
        "vendor_id": 0xFFF0,
        "device_id": 0x0042,
        "hw_rev": 0x0102,
        "fw_rev": 0x0100,
        "serial": 0x00001234,
        "device_class": 0x01,
        "ch_tx": 8,
        "ch_rx": 8,
        "rates_mask": dna.RATE_BIT_48K | dna.RATE_BIT_96K,
        "fixed_latency_samples": 6,
        "flags": dna.FLAG_SUPERFRAME_REQ | dna.FLAG_CLK_SLAVE_CAP,
        "port_label": "WMAS Base 1",
    }
    m.update(overrides)
    return m


class TestLvdsDnaEeprom(unittest.TestCase):
    def test_crc16_check_vector(self):
        self.assertEqual(dna.crc16_ccitt_false(b"123456789"), 0x29B1)
        self.assertEqual(dna.crc16_ccitt_false(b""), 0xFFFF)

    def test_clocking_yaml_zero_fallback(self):
        clk = dna.load_clocking_params()
        self.assertEqual(clk["fallback_count"], 0)
        self.assertEqual(clk["superframe_hz"], 2000)
        self.assertEqual(clk["rates"], (48000, 96000))

    def test_clocking_yaml_missing_fails(self):
        with tempfile.TemporaryDirectory() as td:
            with self.assertRaises(FileNotFoundError):
                dna.load_clocking_params(Path(td) / "missing.yaml")

    def test_round_trip_all_device_classes(self):
        for cls_id, cls_name in dna.DEVICE_CLASSES.items():
            with self.subTest(device_class=hex(cls_id)):
                m = _base_manifest(device_class=cls_id)
                blob = dna.pack_dna(m)
                self.assertEqual(len(blob), dna.DNA_SIZE)
                parsed = dna.unpack_dna(blob)
                self.assertEqual(parsed["device_class_name"], cls_name)
                for k, v in m.items():
                    self.assertEqual(parsed[k], v)
                ok, msg = dna.check_compat(blob, host_major=1)
                self.assertTrue(ok, msg)

    def test_bitflip_crc_rejected(self):
        blob = bytearray(dna.pack_dna(_base_manifest()))
        blob[17] ^= 0x80
        with self.assertRaisesRegex(ValueError, "CRC-16 mismatch"):
            dna.unpack_dna(bytes(blob))
        ok, msg = dna.check_compat(bytes(blob))
        self.assertFalse(ok)
        self.assertIn("CRC-16 mismatch", msg)

    def test_bad_magic_rejected(self):
        blob = bytearray(dna.pack_dna(_base_manifest()))
        blob[0:4] = b"NOPE"
        crc = dna.crc16_ccitt_false(bytes(blob[: dna.DNA_HEADER_SIZE]))
        blob[dna.DNA_HEADER_SIZE :] = struct.pack(">H", crc)
        with self.assertRaisesRegex(ValueError, "bad magic"):
            dna.unpack_dna(bytes(blob))

    def test_proto_major_mismatch_rejected(self):
        blob = dna.pack_dna(_base_manifest(proto_major=2, proto_minor=1))
        ok, msg = dna.check_compat(blob, host_major=1)
        self.assertFalse(ok)
        self.assertIn("major mismatch", msg)

    def test_invalid_rates_flags_and_label_rejected(self):
        for bad in (
            {"rates_mask": 0},
            {"rates_mask": 0x04},
            {"flags": 1 << 15},
            {"device_class": 0x06},
            {"ch_tx": 33},
            {"port_label": "A" * 17},
            {"port_label": "Bad\x07Label"},
            {"port_label": "Caf\u00e9"},
        ):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    dna.pack_dna(_base_manifest(**bad))

    def test_nonzero_reserved_bytes_rejected(self):
        blob = bytearray(dna.pack_dna(_base_manifest()))
        blob[45] = 0x5A
        crc = dna.crc16_ccitt_false(bytes(blob[: dna.DNA_HEADER_SIZE]))
        blob[dna.DNA_HEADER_SIZE :] = struct.pack(">H", crc)
        with self.assertRaisesRegex(ValueError, "reserved"):
            dna.unpack_dna(bytes(blob))

    def test_nonzero_label_tail_rejected(self):
        blob = bytearray(dna.pack_dna(_base_manifest(port_label="Hi")))
        blob[35] = ord("X")
        crc = dna.crc16_ccitt_false(bytes(blob[: dna.DNA_HEADER_SIZE]))
        blob[dna.DNA_HEADER_SIZE :] = struct.pack(">H", crc)
        with self.assertRaisesRegex(ValueError, "non-zero padding"):
            dna.unpack_dna(bytes(blob))

    def test_cli_generate_verify_and_selftest(self):
        script = str(REPO_ROOT / "tools" / "lvds_dna_eeprom.py")
        r_self = subprocess.run(
            [sys.executable, script, "--self-test"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(r_self.returncode, 0, r_self.stderr)
        self.assertIn("LVDS_DNA_EEPROM: PASS", r_self.stdout)

        with tempfile.TemporaryDirectory() as td:
            yml_path = Path(td) / "m.yaml"
            bin_path = Path(td) / "dna.bin"
            yml_path.write_text(yaml.safe_dump(_base_manifest()), encoding="utf-8")
            r_gen = subprocess.run(
                [sys.executable, script, "--generate", str(yml_path), "--out", str(bin_path)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(r_gen.returncode, 0, r_gen.stderr)
            self.assertEqual(bin_path.stat().st_size, dna.DNA_SIZE)

            r_ver = subprocess.run(
                [sys.executable, script, "--verify", str(bin_path)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(r_ver.returncode, 0, r_ver.stderr)
            self.assertIn("compatible:", r_ver.stdout)

            r_bad = subprocess.run(
                [sys.executable, script, "--verify", str(bin_path), "--host-major", "2"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(r_bad.returncode, 1)
            self.assertIn("major mismatch", r_bad.stdout)


if __name__ == "__main__":
    unittest.main()
