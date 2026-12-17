#!/usr/bin/env python3
"""Validate derived invariants and status tags across params/*.yaml."""
from collections import Counter
import math
import pathlib
import sys
import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
PARAMS = ROOT / "params"
VALID_STATUSES = {"LOCKED", "PENDING_DECISION", "PENDING_MEASUREMENT", "VALIDATED"}


def load(name: str) -> dict:
    with open(PARAMS / name, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def check_statuses(obj, path: str, counts: Counter) -> None:
    if isinstance(obj, dict):
        if "status" in obj:
            st = obj["status"]
            assert st in VALID_STATUSES, f"Invalid status '{st}' at {path}"
            if st == "PENDING_DECISION":
                assert "gap" in obj, f"PENDING_DECISION at {path} must reference a GAP-XX"
            counts[st] += 1
        for k, v in obj.items():
            if isinstance(v, dict):
                check_statuses(v, f"{path}.{k}", counts)


def main() -> int:
    sys_doc = load("system.yaml")
    clk_doc = load("clocking.yaml")
    afe_doc = load("analog_frontend.yaml")
    fpga_doc = load("fpga_and_latency.yaml")

    counts: Counter = Counter()
    for name, doc in [
        ("system", sys_doc),
        ("clocking", clk_doc),
        ("analog_frontend", afe_doc),
        ("fpga_and_latency", fpga_doc),
    ]:
        check_statuses(doc, name, counts)

    sys_p = sys_doc["system"]
    clk = clk_doc["clocking"]
    wmas_sync = clk_doc["wmas_coherent_sync"]
    afe = afe_doc["analog_frontend"]
    fpga = fpga_doc["fpga"]

    # 1. System I/O sums
    assert sys_p["front_combo_jacks"] + sys_p["rear_db25_vocal_inputs"] == sys_p["analog_inputs"], \
        "Analog input split mismatch"
    assert sys_p["rear_xlr_outputs"] + sys_p["rear_db25_iem_outputs"] == sys_p["analog_outputs"], \
        "Analog output split mismatch"

    # 2. Clock divisibility checks (superframe & fabric clocks)
    assert clk["mclk_master_hz"] % clk["superframe_hz"] == 0, "MCLK not divisible by 2 kHz superframe"
    assert wmas_sync["wmas_rf_clk_hz"] % clk["superframe_hz"] == 0, "WMAS 40 MHz not divisible by 2 kHz superframe"
    assert clk["fpga_dsp_clk_48k_hz"] == 4 * clk["mclk_master_hz"], "98.304 MHz != 4 * 24.576 MHz"
    assert clk["fpga_dsp_clk_96k_hz"] == 1536 * clk["audio_fsync_96k_hz"], "147.456 MHz != 1536 * 96 kHz"

    # 3. Unified -20 dB balanced H-pad math
    rs = afe["h_pad"]["r_series_ohm"]
    rp = afe["h_pad"]["r_shunt_ohm"]
    z_in = 2.0 * rs + rp
    atten_db = 20.0 * math.log10(rp / z_in)
    assert z_in >= afe["h_pad"]["min_bridging_impedance_ohm"], f"H-pad Z_in {z_in} < 10 kOhm"
    assert abs(atten_db - afe["h_pad"]["target_attenuation_db"]) < 0.25, f"H-pad atten {atten_db:.2f} dB"

    # 4. +24 dBu headroom check at THAT6263 input
    preamp_in_dbu = afe["max_line_input_dbu"] + atten_db
    assert preamp_in_dbu < afe["that6263"]["max_input_dbu"], "THAT6263 clips at +24 dBu with pad"

    # 5. Artix-7 Bank 35 pin budget & XC7A100T resource headroom
    b35 = fpga["bank35_budget"]
    b35_total = (
        b35["ch32_usb_tdm8_pins"]
        + b35["ch32_spi2_irq_pins"]
        + b35["local_codec_tdm_i2s_pins"]
        + b35["clocks_mgmt_misc_max_pins"]
    )
    assert b35_total <= fpga["ios_per_bank"], f"Bank 35 pins {b35_total} > {fpga['ios_per_bank']}"

    avail = fpga["xc7a100t_available"]
    est = fpga["xc7a100t_116ch_96k_est"]
    assert est["dsp48e1_max"] < avail["dsp48e1"] * 0.5
    assert est["bram36"] < avail["bram36"] * 0.5
    assert est["luts"] < avail["luts"] * 0.5

    status_str = ", ".join(f"{k}={counts[k]}" for k in sorted(VALID_STATUSES))
    print(
        f"PARAMS OK: H-pad={atten_db:.2f} dB (Z_in={z_in:.0f} Ohm), "
        f"Bank35={b35_total}/{fpga['ios_per_bank']} pins, "
        f"100T DSP={est['dsp48e1_max']}/{avail['dsp48e1']}, "
        f"BRAM={est['bram36']}/{avail['bram36']}, LUT={est['luts']}/{avail['luts']} | "
        f"Status({status_str})"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
