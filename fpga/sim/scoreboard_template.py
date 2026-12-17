"""Two-tier cocotb scoreboard skeleton for FPGA DSP RTL verification.

Implements the separation defined in docs/13-fpga-dsp-rtl-acceptance-standards.md:
- Tier 1: RTL vs. bit-accurate quantized model (bit-exact, zero tolerance).
- Tier 2: Bit-accurate quantized model vs. float64 intent (analytically derived gates).
"""


async def score_lti_block(
    dut,
    drive_fn,
    bit_model_fn,
    float64_intent_fn,
    sig,
    params,
    *,
    rms_dbfs_fn,
    max_spur_dbfs_fn,
    mag_mask_ok_fn,
    idle_settles_fn,
    tier2_rms_limit_dbfs: float = -118.0,
    tier2_spur_limit_dbfs: float = -125.0,
    tier2_mag_tol_db: float = 0.02,
):
    y_rtl = await drive_fn(dut, sig, params)
    y_bit = bit_model_fn(sig, params)
    y_f64 = float64_intent_fn(sig, params)

    # Tier 1: Implementation (exact, no epsilon)
    assert y_rtl == y_bit, "TIER 1 FAIL: RTL != bit-accurate quantized model"

    # Tier 2: Intent (design-time derived masks; never widen on failure)
    diff = y_bit - y_f64
    assert rms_dbfs_fn(diff) < tier2_rms_limit_dbfs, "TIER 2 FAIL: residual RMS"
    assert max_spur_dbfs_fn(diff) < tier2_spur_limit_dbfs, "TIER 2 FAIL: discrete spur"
    assert mag_mask_ok_fn(y_bit, y_f64, tol_db=tier2_mag_tol_db), "TIER 2 FAIL: mag mask"

    # Independent assertions (no tolerance)
    assert int(dut.sat_flag.value) == 0, "ASSERTION FAIL: saturation flag asserted"
    assert idle_settles_fn(y_bit), "ASSERTION FAIL: idle tail / limit-cycle detected"
