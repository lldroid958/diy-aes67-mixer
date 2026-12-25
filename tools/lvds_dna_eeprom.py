#!/usr/bin/env python3
"""LVDS-EXP v1.0 I2C DNA EEPROM image generator & validator CLI (GAP-19).

Implements the out-of-band I2C DNA EEPROM manifest format described in
docs/16-open-lvds-expansion-and-devkit.md (§5.3 Versioning, Device ID &
Capability Discovery; §7.4 EEPROM / DNA Image Generator CLI).

Zero-fallback parameter loading: reads params/clocking.yaml strictly and
records fallback_count == 0 (AGENTS.md §4.6).

ASSUMPTION: Exact 64-byte big-endian binary layout (offsets 0..63) is not yet
frozen in an ECO; offsets are tagged below and protected by CRC-16/CCITT-FALSE
(poly 0x1021, init 0xFFFF) matching fpga/rtl/lvds_expansion_link.sv.

CLI:
  python tools/lvds_dna_eeprom.py --generate manifest.yaml --out dna.bin
  python tools/lvds_dna_eeprom.py --verify dna.bin
  python tools/lvds_dna_eeprom.py --dump dna.bin
  python tools/lvds_dna_eeprom.py --self-test   # prints LVDS_DNA_EEPROM: PASS
"""
from __future__ import annotations

import argparse
import json
import struct
import sys
import tempfile
from pathlib import Path
from typing import Any

try:
    import yaml
except ImportError as exc:
    raise SystemExit("Missing dependency: pyyaml") from exc

REPO_ROOT = Path(__file__).resolve().parents[1]
CLOCKING_YAML = REPO_ROOT / "params" / "clocking.yaml"

# ASSUMPTION: 64-byte big-endian EEPROM image layout (docs/16 §5.3 fields).
DNA_MAGIC = b"LVDE"
DNA_SIZE = 64
DNA_HEADER_SIZE = 62  # bytes 0..61 covered by CRC-16/CCITT-FALSE
DNA_STRUCT = struct.Struct(">4sBBHHHHIBBBBHH16s20sH")
assert DNA_STRUCT.size == DNA_SIZE

HOST_PROTO_MAJOR = 1
RATE_BIT_48K = 0x01
RATE_BIT_96K = 0x02
RATES_MASK_ALLOWED = RATE_BIT_48K | RATE_BIT_96K

# ASSUMPTION: capability flag bit assignments (docs/16 §5.3 `flags` row).
FLAG_SUPERFRAME_REQ = 1 << 0
FLAG_INSERT_CAPABLE = 1 << 1
FLAG_CLK_MASTER_CAP = 1 << 2
FLAG_CLK_SLAVE_CAP = 1 << 3
FLAG_SELF_POWERED = 1 << 4
FLAGS_ALLOWED_MASK = (
    FLAG_SUPERFRAME_REQ
    | FLAG_INSERT_CAPABLE
    | FLAG_CLK_MASTER_CAP
    | FLAG_CLK_SLAVE_CAP
    | FLAG_SELF_POWERED
)

DEVICE_CLASSES: dict[int, str] = {
    0x01: "WMAS Baseband",
    0x02: "Co-Located Mixer Stack (Unit A/B)",
    0x03: "External ADC/DAC Stagebox",
    0x04: "External DSP/FX Co-Processor",
    0x05: "Recorder/Analyzer",
    0xFF: "Custom/Experimental",
}

MAX_CHANNELS = 32
PORT_LABEL_BYTES = 16
RESERVED_BYTES = 20


def load_clocking_params(path: Path = CLOCKING_YAML) -> dict[str, Any]:
    """Load params/clocking.yaml with zero silent fallbacks."""
    if not path.is_file():
        raise FileNotFoundError(f"clocking params not found: {path}")
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or "clocking" not in data:
        raise ValueError("missing top-level 'clocking' mapping")
    clk = data["clocking"]
    if not isinstance(clk, dict):
        raise ValueError("'clocking' must be a mapping")
    required = ("superframe_hz", "audio_fsync_48k_hz", "audio_fsync_96k_hz")
    for key in required:
        if key not in clk or not isinstance(clk[key], int):
            raise ValueError(f"missing or non-integer clocking.{key}")
    if clk["superframe_hz"] != 2000:
        raise ValueError(f"unexpected superframe_hz: {clk['superframe_hz']} (expected 2000)")
    if clk["audio_fsync_48k_hz"] != 48000 or clk["audio_fsync_96k_hz"] != 96000:
        raise ValueError("unexpected audio_fsync rates in clocking.yaml")
    return {
        "superframe_hz": clk["superframe_hz"],
        "rates": (clk["audio_fsync_48k_hz"], clk["audio_fsync_96k_hz"]),
        "fallback_count": 0,
    }


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflect, xorout 0.

    Matches fpga/rtl/lvds_expansion_link.sv crc16_nib().
    """
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def _require_int_range(manifest: dict[str, Any], key: str, lo: int, hi: int) -> int:
    if key not in manifest:
        raise ValueError(f"missing required field: {key}")
    val = manifest[key]
    if isinstance(val, bool) or not isinstance(val, int):
        raise ValueError(f"{key} must be an integer, got {type(val).__name__}")
    if not (lo <= val <= hi):
        raise ValueError(f"{key}={val} out of range [{lo}, {hi}]")
    return val


def validate_manifest(manifest: dict[str, Any]) -> dict[str, Any]:
    """Validate and normalize an LVDS-EXP DNA manifest dictionary."""
    if not isinstance(manifest, dict):
        raise ValueError("manifest must be a mapping")

    # Verify against params/clocking.yaml with zero silent fallbacks.
    clk = load_clocking_params()
    assert clk["fallback_count"] == 0

    proto_major = _require_int_range(manifest, "proto_major", 0, 0xFF)
    proto_minor = _require_int_range(manifest, "proto_minor", 0, 0xFF)
    vendor_id = _require_int_range(manifest, "vendor_id", 0, 0xFFFF)
    device_id = _require_int_range(manifest, "device_id", 0, 0xFFFF)
    hw_rev = _require_int_range(manifest, "hw_rev", 0, 0xFFFF)
    fw_rev = _require_int_range(manifest, "fw_rev", 0, 0xFFFF)
    serial = _require_int_range(manifest, "serial", 0, 0xFFFFFFFF)
    device_class = _require_int_range(manifest, "device_class", 0, 0xFF)
    if device_class not in DEVICE_CLASSES:
        raise ValueError(
            f"unsupported device_class=0x{device_class:02X}; "
            f"allowed={[hex(k) for k in sorted(DEVICE_CLASSES)]}"
        )

    ch_tx = _require_int_range(manifest, "ch_tx", 0, MAX_CHANNELS)
    ch_rx = _require_int_range(manifest, "ch_rx", 0, MAX_CHANNELS)
    rates_mask = _require_int_range(manifest, "rates_mask", 1, RATES_MASK_ALLOWED)
    if rates_mask & ~RATES_MASK_ALLOWED:
        raise ValueError(f"rates_mask=0x{rates_mask:02X} has reserved bits set")

    fixed_latency_samples = _require_int_range(manifest, "fixed_latency_samples", 0, 0xFFFF)
    flags = _require_int_range(manifest, "flags", 0, 0xFFFF)
    if flags & ~FLAGS_ALLOWED_MASK:
        raise ValueError(f"flags=0x{flags:04X} has reserved bits set")

    if "port_label" not in manifest or not isinstance(manifest["port_label"], str):
        raise ValueError("port_label must be a string")
    label = manifest["port_label"]
    if len(label) > PORT_LABEL_BYTES:
        raise ValueError(f"port_label exceeds {PORT_LABEL_BYTES} ASCII bytes")
    if any(not (0x20 <= ord(ch) <= 0x7E) for ch in label):
        raise ValueError("port_label must contain printable ASCII only (0x20..0x7E)")

    return {
        "proto_major": proto_major,
        "proto_minor": proto_minor,
        "vendor_id": vendor_id,
        "device_id": device_id,
        "hw_rev": hw_rev,
        "fw_rev": fw_rev,
        "serial": serial,
        "device_class": device_class,
        "ch_tx": ch_tx,
        "ch_rx": ch_rx,
        "rates_mask": rates_mask,
        "fixed_latency_samples": fixed_latency_samples,
        "flags": flags,
        "port_label": label,
    }


def pack_dna(manifest: dict[str, Any]) -> bytes:
    """Validate manifest and encode a 64-byte LVDS-EXP DNA EEPROM image."""
    m = validate_manifest(manifest)
    label_raw = m["port_label"].encode("ascii").ljust(PORT_LABEL_BYTES, b"\x00")
    reserved = b"\x00" * RESERVED_BYTES
    body = DNA_STRUCT.pack(
        DNA_MAGIC,
        m["proto_major"],
        m["proto_minor"],
        m["vendor_id"],
        m["device_id"],
        m["hw_rev"],
        m["fw_rev"],
        m["serial"],
        m["device_class"],
        m["ch_tx"],
        m["ch_rx"],
        m["rates_mask"],
        m["fixed_latency_samples"],
        m["flags"],
        label_raw,
        reserved,
        0,
    )[:DNA_HEADER_SIZE]
    crc = crc16_ccitt_false(body)
    return body + struct.pack(">H", crc)


def unpack_dna(blob: bytes) -> dict[str, Any]:
    """Decode and strictly verify a 64-byte LVDS-EXP DNA EEPROM image."""
    if not isinstance(blob, (bytes, bytearray)):
        raise ValueError("blob must be bytes")
    if len(blob) != DNA_SIZE:
        raise ValueError(f"invalid DNA image length {len(blob)} (expected {DNA_SIZE})")
    raw = bytes(blob)
    expected_crc = crc16_ccitt_false(raw[:DNA_HEADER_SIZE])
    (
        magic,
        proto_major,
        proto_minor,
        vendor_id,
        device_id,
        hw_rev,
        fw_rev,
        serial,
        device_class,
        ch_tx,
        ch_rx,
        rates_mask,
        fixed_latency_samples,
        flags,
        label_raw,
        reserved,
        stored_crc,
    ) = DNA_STRUCT.unpack(raw)

    if magic != DNA_MAGIC:
        raise ValueError(f"bad magic {magic!r} (expected {DNA_MAGIC!r})")
    if stored_crc != expected_crc:
        raise ValueError(
            f"CRC-16 mismatch: stored=0x{stored_crc:04X}, computed=0x{expected_crc:04X}"
        )
    if any(b != 0 for b in reserved):
        raise ValueError("non-zero bytes in reserved region")

    # Reject non-zero trailing bytes after the first NUL terminator.
    nul_pos = label_raw.find(b"\x00")
    if nul_pos != -1:
        if any(b != 0 for b in label_raw[nul_pos:]):
            raise ValueError("non-zero padding after NUL in port_label")
        label_bytes = label_raw[:nul_pos]
    else:
        label_bytes = label_raw
    if any(not (0x20 <= b <= 0x7E) for b in label_bytes):
        raise ValueError("port_label contains non-printable ASCII bytes")

    manifest = {
        "proto_major": proto_major,
        "proto_minor": proto_minor,
        "vendor_id": vendor_id,
        "device_id": device_id,
        "hw_rev": hw_rev,
        "fw_rev": fw_rev,
        "serial": serial,
        "device_class": device_class,
        "ch_tx": ch_tx,
        "ch_rx": ch_rx,
        "rates_mask": rates_mask,
        "fixed_latency_samples": fixed_latency_samples,
        "flags": flags,
        "port_label": label_bytes.decode("ascii"),
    }
    validated = validate_manifest(manifest)
    validated["crc16"] = stored_crc
    validated["device_class_name"] = DEVICE_CLASSES[device_class]
    return validated


def check_compat(blob: bytes, host_major: int = HOST_PROTO_MAJOR) -> tuple[bool, str]:
    """Check whether a DNA image is valid and compatible with host_major."""
    try:
        info = unpack_dna(blob)
    except ValueError as exc:
        return False, f"invalid DNA image: {exc}"
    if info["proto_major"] != host_major:
        return (
            False,
            f"protocol major mismatch: module v{info['proto_major']}.{info['proto_minor']} "
            f"vs host v{host_major}.x",
        )
    return (
        True,
        f"compatible: v{info['proto_major']}.{info['proto_minor']} "
        f"{info['device_class_name']} ({info['port_label']})",
    )


def _sample_manifest() -> dict[str, Any]:
    return {
        "proto_major": 1,
        "proto_minor": 0,
        "vendor_id": 0xFFF0,
        "device_id": 0x0001,
        "hw_rev": 0x0100,
        "fw_rev": 0x0100,
        "serial": 0x20261225,
        "device_class": 0xFF,
        "ch_tx": 8,
        "ch_rx": 8,
        "rates_mask": RATE_BIT_48K | RATE_BIT_96K,
        "fixed_latency_samples": 4,
        "flags": FLAG_SUPERFRAME_REQ | FLAG_INSERT_CAPABLE | FLAG_CLK_SLAVE_CAP,
        "port_label": "ADK Loopback",
    }


def self_test() -> int:
    # 1. Standard CRC-16/CCITT-FALSE check vector.
    assert crc16_ccitt_false(b"123456789") == 0x29B1, "CRC-16 check vector failed"
    # 2. Zero-fallback clocking.yaml load.
    clk = load_clocking_params()
    assert clk["fallback_count"] == 0 and clk["superframe_hz"] == 2000
    # 3. Round-trip pack/unpack across all 6 device classes.
    for cls_id in sorted(DEVICE_CLASSES):
        m = _sample_manifest()
        m["device_class"] = cls_id
        blob = pack_dna(m)
        assert len(blob) == DNA_SIZE
        parsed = unpack_dna(blob)
        for k, v in m.items():
            assert parsed[k] == v, f"mismatch on {k}: {parsed[k]} != {v}"
        ok, _ = check_compat(blob, host_major=1)
        assert ok
    # 4. Reject bad CRC and major-version mismatch.
    blob = bytearray(pack_dna(_sample_manifest()))
    blob[10] ^= 0x01
    ok, _ = check_compat(bytes(blob), host_major=1)
    assert not ok
    m_v2 = _sample_manifest()
    m_v2["proto_major"] = 2
    ok, msg = check_compat(pack_dna(m_v2), host_major=1)
    assert not ok and "major mismatch" in msg
    # 5. Temp-dir YAML -> BIN round-trip.
    with tempfile.TemporaryDirectory() as td:
        yml_path = Path(td) / "manifest.yaml"
        bin_path = Path(td) / "dna.bin"
        yml_path.write_text(yaml.safe_dump(_sample_manifest()), encoding="utf-8")
        bin_path.write_bytes(pack_dna(yaml.safe_load(yml_path.read_text(encoding="utf-8"))))
        ok, _ = check_compat(bin_path.read_bytes(), host_major=1)
        assert ok
    print("LVDS_DNA_EEPROM: PASS")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="LVDS-EXP v1.0 DNA EEPROM CLI (GAP-19)")
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--generate", type=Path, help="Input YAML manifest path")
    group.add_argument("--verify", type=Path, help="Verify a 64-byte DNA EEPROM binary")
    group.add_argument("--dump", type=Path, help="Decode and print a 64-byte DNA binary as JSON")
    group.add_argument("--self-test", action="store_true", help="Run built-in self-test")
    parser.add_argument("--out", type=Path, help="Output binary path (for --generate)")
    parser.add_argument("--host-major", type=int, default=HOST_PROTO_MAJOR, help="Expected proto_major")
    args = parser.parse_args(argv)

    if args.self_test:
        return self_test()

    if args.generate:
        if not args.out:
            parser.error("--out is required with --generate")
        manifest = yaml.safe_load(args.generate.read_text(encoding="utf-8"))
        blob = pack_dna(manifest)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_bytes(blob)
        print(f"Wrote {len(blob)} bytes to {args.out}")
        return 0

    if args.verify:
        ok, msg = check_compat(args.verify.read_bytes(), host_major=args.host_major)
        print(msg)
        return 0 if ok else 1

    if args.dump:
        info = unpack_dna(args.dump.read_bytes())
        print(json.dumps(info, indent=2, sort_keys=True))
        return 0

    return 2


if __name__ == "__main__":
    raise SystemExit(main())
