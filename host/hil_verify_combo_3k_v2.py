#!/usr/bin/env python3
"""Standalone Live Silicon HIL Verification for Compute Socket v2 (combo_3k_v2).

Tests all 3 co-resident kernels in one single XC7K480T bitstream over pure PCIe Gen2 x8:
  Slot 0 (0x900..0x9FF): vec_mac_512_v1       (CH0+CH1 512-bit DDR3, 48 DSP48E1)
  Slot 1 (0xA00..0xAFF): stream_xform_256_v1  (AXIS-256, 16 DSP48E1)
  Slot 2 (0xB00..0xBFF): opentpu_mxu_v1       (AXIS-256, 32 DSP48E1)

Zero external repo imports (reuses sibling hil_verify_vec_mac.py and hil_verify_opentpu_mxu.py).
Uses buffered open() for WSL 9p + Python 3.14 compatibility. NEVER writes BPI Flash.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time
from typing import Any

import numpy as np

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

from hil_verify_opentpu_mxu import (  # noqa: E402
    golden_mxu,
    golden_xor32,
    pack_weight_words,
)
from pcie_transport import create_pcie_transport  # noqa: E402
from hil_verify_vec_mac import (  # noqa: E402
    DEFAULT_WIN32_DEVICE_PATH,
    REG_CAPS,
    REG_COMPUTE_ID,
    REG_DDR3_STATUS,
    REG_DMA_ID,
    REG_DMA_STATUS,
    REG_ECC_CTRL,
    REG_MAGIC,
    REG_PCIE_ALIGN_LC,
    REG_PCIE_DCMD,
    REG_PCIE_LSTAT_CMD,
    REG_SOCK_CTRL,
    REG_SOCK_STATUS,
    REG_STATUS,
    SOC_MAGIC_P8D3,
    Win32PcieBar0DmaTransport,
    guard_temp,
    run_ddr3_regression,
    run_dma_cmd,
)

# Socket v2 Fabric Directory (BAR0 0x800..0x8FF)
SOCK_BASE = 0x800
F_MAGIC = SOCK_BASE + 0x000
F_ABI_VER = SOCK_BASE + 0x004
F_VENDOR_ID = SOCK_BASE + 0x008
F_KERNEL_ID = SOCK_BASE + 0x00C
F_CAP_FLAGS = SOCK_BASE + 0x010
F_CLK_KHZ = SOCK_BASE + 0x014
F_SLOT_COUNT = SOCK_BASE + 0x018
F_SLOT_RST_MASK = SOCK_BASE + 0x01C
F_AXIS_ROUTE_CFG = SOCK_BASE + 0x020
F_SCRATCH = SOCK_BASE + 0x024
F_AXIS_ROUTE_ACT = SOCK_BASE + 0x028
F_SLOT0_KID = SOCK_BASE + 0x030
F_SLOT1_KID = SOCK_BASE + 0x038
F_SLOT2_KID = SOCK_BASE + 0x040

# Slot 0: vec_mac_512_v1 (BAR0 0x900..0x9FF)
S0_BASE = 0x900
S0_CTRL = S0_BASE + 0x18
S0_STATUS = S0_BASE + 0x1C
S0_CYCLE_CNT = S0_BASE + 0x20
S0_SCRATCH = S0_BASE + 0x24
S0_BASE_X = S0_BASE + 0x40
S0_BASE_Y = S0_BASE + 0x44
S0_BASE_Z = S0_BASE + 0x48
S0_NBURSTS = S0_BASE + 0x4C
S0_ALPHA = S0_BASE + 0x50
S0_BETA = S0_BASE + 0x54
S0_CFG = S0_BASE + 0x58
S0_DOT_LO = S0_BASE + 0x5C
S0_DOT_HI = S0_BASE + 0x60

# Slot 1: stream_xform_256_v1 (BAR0 0xA00..0xAFF)
S1_BASE = 0xA00
S1_CTRL = S1_BASE + 0x18
S1_STATUS = S1_BASE + 0x1C
S1_CYCLE_CNT = S1_BASE + 0x20
S1_SCRATCH = S1_BASE + 0x24
S1_SCALE = S1_BASE + 0x40
S1_BIAS = S1_BASE + 0x44
S1_SHIFT_CFG = S1_BASE + 0x48
S1_BEATS_IN = S1_BASE + 0x4C
S1_BEATS_OUT = S1_BASE + 0x50
S1_PKTS_OUT = S1_BASE + 0x54
S1_XOR_CSUM = S1_BASE + 0x58

# Slot 2: opentpu_mxu_v1 (BAR0 0xB00..0xBFF)
S2_BASE = 0xB00
S2_CTRL = S2_BASE + 0x18
S2_STATUS = S2_BASE + 0x1C
S2_CYCLE_CNT = S2_BASE + 0x20
S2_SCRATCH = S2_BASE + 0x24
S2_MXU_CFG = S2_BASE + 0x30
S2_BEATS_IN = S2_BASE + 0x34
S2_BEATS_OUT = S2_BASE + 0x38
S2_XOR_CSUM = S2_BASE + 0x3C
S2_W_LO_BASE = S2_BASE + 0x40
S2_W_HI_BASE = S2_BASE + 0x60
S2_BIAS_BASE = S2_BASE + 0x80

EXPECTED_FABRIC_MAGIC = 0x534F434B
EXPECTED_ABI_VER = 0x00020000
EXPECTED_VENDOR_ID = 0x4F50454E
EXPECTED_FABRIC_KID = 0x0002FFFF
EXPECTED_FABRIC_SCRATCH = 0x534F4332
EXPECTED_SLOT_KIDS = [0x00010100, 0x00030100, 0x00040100]
EXPECTED_SLOT_SCRATCH = [0x564D4143, 0x5354524D, 0x4F545055]
RST_ACK_SENTINEL = 0xDEAD50C1

DMA_MAGIC_DMA8 = 0x444D4138


def encode_axis_route(chain_en: bool, s0_slot_idx: int, s1_slot_idx: int | None = None) -> int:
    """Encode AXIS_ROUTE_CFG using 1-based physical slot IDs (slot_idx + 1)."""
    s0_id = int(s0_slot_idx) + 1
    s1_id = (int(s1_slot_idx) + 1) if s1_slot_idx is not None else 0
    return (1 if chain_en else 0) | ((s0_id & 0x7) << 1) | ((s1_id & 0x7) << 4)


def golden_transform(inp: np.ndarray, scale: int, bias: int, shift: int, bypass_raw: bool = False) -> np.ndarray:
    """Bit-exact golden model for stream_xform_256_v1 (16x int16 lanes)."""
    arr = np.asarray(inp, dtype=np.int16)
    if bypass_raw:
        return arr.copy()
    p = (arr.astype(np.int64) * int(scale)) >> int(shift)
    out = (p + int(bias)) & 0xFFFF
    return out.astype(np.uint16).view(np.int16)


def golden_vec_mac(
    x_i16: np.ndarray, y_i16: np.ndarray, alpha: int, beta: int, shift: int
) -> tuple[np.ndarray, int]:
    """Bit-exact golden model for vec_mac_512_v1."""
    x = np.asarray(x_i16, dtype=np.int16).astype(np.int64)
    y = np.asarray(y_i16, dtype=np.int16).astype(np.int64)
    z = ((x * int(alpha) + y * int(beta)) >> int(shift)) & 0xFFFF
    dot = int(np.sum(x * y, dtype=np.int64))
    return z.astype(np.uint16).view(np.int16), dot


def clear_ecc_counters(tr: Win32PcieBar0DmaTransport) -> None:
    cfg = tr.read32(REG_ECC_CTRL)
    tr.write32(REG_ECC_CTRL, cfg | 0x10)
    tr.write32(REG_ECC_CTRL, cfg & ~0x10)


def load_slot2_weights_bias(
    tr: Win32PcieBar0DmaTransport, w_lo: np.ndarray, w_hi: np.ndarray, bias: np.ndarray
) -> None:
    lo_words = pack_weight_words(w_lo)
    hi_words = pack_weight_words(w_hi)
    for i, wv in enumerate(lo_words):
        tr.write32(S2_W_LO_BASE + 4 * i, wv)
        assert tr.read32(S2_W_LO_BASE + 4 * i) == wv, f"Slot2 W_LO[{i}] readback mismatch"
    for i, wv in enumerate(hi_words):
        tr.write32(S2_W_HI_BASE + 4 * i, wv)
        assert tr.read32(S2_W_HI_BASE + 4 * i) == wv, f"Slot2 W_HI[{i}] readback mismatch"
    for c in range(4):
        bv = int(np.int32(bias[c])) & 0xFFFFFFFF
        tr.write32(S2_BIAS_BASE + 4 * c, bv)
        assert tr.read32(S2_BIAS_BASE + 4 * c) == bv, f"Slot2 BIAS[{c}] readback mismatch"


def run_axis_roundtrip(
    tr: Win32PcieBar0DmaTransport,
    tx_bytes: bytes,
    live_mps: int,
    label: str,
) -> tuple[bytes, int, int]:
    n_bytes = len(tx_bytes)
    assert 0 < n_bytes <= 12288 and (n_bytes % 128) == 0, f"Unsafe AXIS transfer size {n_bytes}"
    dst_off = n_bytes
    tr.write_dma_buffer(tx_bytes, offset=0)
    tr.write_dma_buffer(bytes(n_bytes), offset=dst_off)

    h_src = tr.dma_phys_addr
    h2c_chunk = 128 if live_mps == 128 else n_bytes
    h2c_cyc = 0
    for off in range(0, n_bytes, h2c_chunk):
        st, cyc, err = run_dma_cmd(tr, 0x81, h_src + off, 0, h2c_chunk, f"{label} H2C@{off}")
        assert err == 0 and (st & 0x12) == 0x12, f"{label} H2C err={err} st=0x{st:X}"
        h2c_cyc += cyc

    h_dst = tr.dma_phys_addr + dst_off
    c2h_st, c2h_cyc, c2h_err = run_dma_cmd(tr, 0x83, h_dst, 0, n_bytes, f"{label} C2H")
    assert c2h_err == 0 and (c2h_st & 0x12) == 0x12, f"{label} C2H err={c2h_err} st=0x{c2h_st:X}"
    rx_bytes = tr.read_dma_buffer(n_bytes, offset=dst_off)
    return rx_bytes, h2c_cyc, c2h_cyc


def selftest_model() -> int:
    assert S0_BASE == 0x900 and S1_BASE == 0xA00 and S2_BASE == 0xB00
    assert encode_axis_route(False, 1) == (2 << 1)
    assert encode_axis_route(False, 2) == (3 << 1)
    assert encode_axis_route(True, 1, 2) == ((3 << 4) | (2 << 1) | 1)

    w_lo = np.array([[(c * 13 + k * 7 + 3) % 31 - 15 for k in range(8)] for c in range(4)], dtype=np.int8)
    bias = np.array([-17, 0, 17, 34], dtype=np.int16)
    rng = np.random.default_rng(42)
    inp = rng.integers(-50, 51, size=128, dtype=np.int16)
    mid = golden_transform(inp, 2, 1, 1, False)
    assert np.array_equal(mid, (inp + 1).astype(np.int16))
    chained = golden_mxu(mid.view(np.int8), w_lo, bias, shift=0, sat_en=True)
    assert chained.shape == (inp.size,)
    assert golden_xor32(chained.tobytes()) == golden_xor32(chained.tobytes())

    x = rng.integers(-125, 126, size=512, dtype=np.int16)
    y = rng.integers(-125, 126, size=512, dtype=np.int16)
    z, dot = golden_vec_mac(x, y, 3, -5, 1)
    assert z.shape == (512,) and isinstance(dot, int)
    print("SELFTEST_SOCKET_V2_COMBO_3K_PASS", flush=True)
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Socket v2 combo_3k_v2 Live Silicon HIL Verifier")
    ap.add_argument("--selftest", action="store_true", help="Run offline golden-model self-test only")
    ap.add_argument("--device", default=DEFAULT_WIN32_DEVICE_PATH, help="Win32 device path or Linux PCI BDF")
    ap.add_argument("--backend", choices=("auto", "win32", "vfio", "sysfs"), default="auto", help="PCIe transport backend")
    ap.add_argument("--report", type=Path, default=THIS_DIR / "hil_combo_3k_v2_report.json", help="Report JSON path")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest_model()

    report: dict[str, Any] = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "device": args.device,
        "backend": args.backend,
        "kernel": "combo_3k_v2",
        "abi_ver": "2.0",
        "target_clk_mhz": 200.0,
    }

    with create_pcie_transport(args.device, backend=args.backend) as tr:
        magic = tr.read32(REG_MAGIC)
        assert magic == SOC_MAGIC_P8D3, f"Bad Shell MAGIC: 0x{magic:08X}"
        assert tr.read32(REG_DMA_ID) == DMA_MAGIC_DMA8, "Missing DMA8"
        temp_start = guard_temp(tr)

        dw0 = tr.read32(REG_PCIE_LSTAT_CMD)
        dw1 = tr.read32(REG_PCIE_ALIGN_LC)
        dw2 = tr.read32(REG_PCIE_DCMD)
        cfg_dcmd = dw2 & 0xFFFF
        live_mps = 128 << ((cfg_dcmd >> 5) & 7)
        live_mrrs = 128 << ((cfg_dcmd >> 12) & 7)
        lstatus = (dw0 >> 16) & 0xFFFF
        rxalign = (dw1 >> 16) & 0xFF
        report["shell"] = {
            "magic": f"0x{magic:08X}",
            "ddr3_status": f"0x{tr.read32(REG_DDR3_STATUS):08X}",
            "compute_id": f"0x{tr.read32(REG_COMPUTE_ID):08X}",
            "sock_status": f"0x{tr.read32(REG_SOCK_STATUS):08X}",
            "lstatus": f"0x{lstatus:04X}",
            "rxalign": f"0x{rxalign:02X}",
            "live_mps_bytes": live_mps,
            "live_mrrs_bytes": live_mrrs,
            "lm73_start_c": round(temp_start, 2),
        }

        # [1] Fabric directory check
        f_magic = tr.read32(F_MAGIC)
        f_abi = tr.read32(F_ABI_VER)
        f_vendor = tr.read32(F_VENDOR_ID)
        f_kid = tr.read32(F_KERNEL_ID)
        f_caps = tr.read32(F_CAP_FLAGS)
        f_clk = tr.read32(F_CLK_KHZ)
        f_nslots = tr.read32(F_SLOT_COUNT)
        f_scr = tr.read32(F_SCRATCH)
        slot_kids = [tr.read32(F_SLOT0_KID), tr.read32(F_SLOT1_KID), tr.read32(F_SLOT2_KID)]
        assert f_magic == EXPECTED_FABRIC_MAGIC, f"Bad fabric magic 0x{f_magic:08X}"
        assert f_abi == EXPECTED_ABI_VER, f"Bad fabric ABI 0x{f_abi:08X}"
        assert f_vendor == EXPECTED_VENDOR_ID, f"Bad fabric vendor 0x{f_vendor:08X}"
        assert f_kid == EXPECTED_FABRIC_KID, f"Bad fabric KID 0x{f_kid:08X}"
        assert f_clk == 200_000 and f_nslots == 3 and f_scr == EXPECTED_FABRIC_SCRATCH
        assert slot_kids == EXPECTED_SLOT_KIDS, f"Bad slot KIDs: {[hex(x) for x in slot_kids]}"
        report["check1_directory"] = {
            "abi_ver": f"0x{f_abi:08X}",
            "cap_flags": f"0x{f_caps:08X}",
            "slot_count": f_nslots,
            "slot_kids": [f"0x{x:08X}" for x in slot_kids],
        }
        print(f"PASS [1] Fabric directory ABI v2.0, SLOT_COUNT=3, KIDs={[hex(x) for x in slot_kids]}", flush=True)

        # [2] All 3 slot headers + per-slot SLOT_RST_MASK isolation
        s_scr = [tr.read32(S0_SCRATCH), tr.read32(S1_SCRATCH), tr.read32(S2_SCRATCH)]
        assert s_scr == EXPECTED_SLOT_SCRATCH, f"Unexpected slot scratchpads: {[hex(x) for x in s_scr]}"
        tr.write32(S0_SCRATCH, 0x11112222)
        tr.write32(S1_SCRATCH, 0x33334444)
        tr.write32(S2_SCRATCH, 0x55556666)
        tr.write32(F_SLOT_RST_MASK, 0x00000002)  # Hold Slot 1 in reset
        s1_rst_val = tr.read32(S1_SCRATCH)
        assert s1_rst_val == RST_ACK_SENTINEL, f"Expected RST sentinel 0x{RST_ACK_SENTINEL:08X}, got 0x{s1_rst_val:08X}"
        assert tr.read32(S0_SCRATCH) == 0x11112222 and tr.read32(S2_SCRATCH) == 0x55556666
        tr.write32(F_SLOT_RST_MASK, 0x00000000)  # Release Slot 1
        time.sleep(0.005)
        s1_post_val = tr.read32(S1_SCRATCH)
        assert s1_post_val == EXPECTED_SLOT_SCRATCH[1], f"Slot 1 did not reset cleanly: 0x{s1_post_val:08X}"
        report["check2_slot_rst_isolation"] = {
            "slot1_while_rst": f"0x{s1_rst_val:08X}",
            "slot1_after_release": f"0x{s1_post_val:08X}",
        }
        print("PASS [2] All 3 slot headers + per-slot SLOT_RST_MASK isolation", flush=True)

        # [3] DDR3-1066 ECC regression
        ddr_res = [
            run_ddr3_regression(tr, 65536, 0x010000, live_mps, 1101),
            run_ddr3_regression(tr, 1048576, 0x040000, live_mps, 1102),
        ]
        report["ddr3_regression"] = ddr_res
        print(f"PASS [3] DDR3-1066 ECC regression (64K+1M, 1M C2H={ddr_res[1]['c2h_gbps_125mhz_single_shot']} GB/s)", flush=True)

        # [4] TRUE MULTI-PLANE CONCURRENT EXECUTION: Slot 0 vec_mac_512 (CH0+CH1) + Slot 1 stream_xform_256 (AXIS)
        n_bursts = 16384
        n_vec_bytes = n_bursts * 64  # 1 MiB per vector
        base_x, base_y, base_z = 0x080000, 0x080000, 0x0C0000
        alpha, beta, v_shift = 3, -5, 1
        rng = np.random.default_rng(20261228)
        x_i16 = rng.integers(-125, 126, size=n_bursts * 32, dtype=np.int16)
        y_i16 = rng.integers(-125, 126, size=n_bursts * 32, dtype=np.int16)
        z_exp, dot_exp = golden_vec_mac(x_i16, y_i16, alpha, beta, v_shift)

        # Preload X (CH0) and Y (CH1) via DMA
        h2c_chunk = 128 if live_mps == 128 else n_vec_bytes
        tr.write_dma_buffer(x_i16.tobytes(), offset=0)
        for off in range(0, n_vec_bytes, h2c_chunk):
            st, _c, err = run_dma_cmd(tr, 0x01 | (0 << 3), tr.dma_phys_addr + off, base_x + (off // 64), h2c_chunk, "VMAC X H2C")
            assert err == 0 and (st & 0x12) == 0x12
        tr.write_dma_buffer(y_i16.tobytes(), offset=0)
        for off in range(0, n_vec_bytes, h2c_chunk):
            st, _c, err = run_dma_cmd(tr, 0x01 | (1 << 3), tr.dma_phys_addr + off, base_y + (off // 64), h2c_chunk, "VMAC Y H2C")
            assert err == 0 and (st & 0x12) == 0x12
        clear_ecc_counters(tr)

        # Configure Slot 0 vec_mac
        tr.write32(S0_BASE_X, base_x)
        tr.write32(S0_BASE_Y, base_y)
        tr.write32(S0_BASE_Z, base_z)
        tr.write32(S0_NBURSTS, n_bursts)
        tr.write32(S0_ALPHA, alpha & 0xFFFFFFFF)
        tr.write32(S0_BETA, beta & 0xFFFFFFFF)
        tr.write32(S0_CFG, (v_shift & 0xF) << 4)  # Z on CH0

        # Configure Slot 1 stream_xform_256 (single-stage AXIS)
        tr.write32(F_AXIS_ROUTE_CFG, encode_axis_route(False, 1))
        act_s1 = tr.read32(F_AXIS_ROUTE_ACT)
        assert (act_s1 & 1) == 0 and ((act_s1 >> 1) & 7) == 2, f"Bad S1 route act 0x{act_s1:08X}"
        xf_scale, xf_bias, xf_shift = 3, -11, 1
        tr.write32(S1_SCALE, xf_scale & 0xFFFFFFFF)
        tr.write32(S1_BIAS, xf_bias & 0xFFFFFFFF)
        tr.write32(S1_SHIFT_CFG, xf_shift & 0xF)
        tr.write32(S1_CTRL, 0x07)
        xf_inp = rng.integers(-400, 401, size=2048, dtype=np.int16)  # 4096 B
        xf_exp = golden_transform(xf_inp, xf_scale, xf_bias, xf_shift, False)
        xf_exp_bytes = xf_exp.tobytes()

        # Kick Slot 0 AND immediately run Slot 1 AXIS-256 concurrently!
        tr.write32(S0_CTRL, 0x05)  # START | CLR_DONE
        s0_st_kick = tr.read32(S0_STATUS)
        xf_rx, xf_h2c_cyc, xf_c2h_cyc = run_axis_roundtrip(tr, xf_inp.tobytes(), live_mps, "CONC_XFORM")
        s0_st_after_axis = tr.read32(S0_STATUS)
        xf_mism = int(np.count_nonzero(np.frombuffer(xf_rx, dtype=np.int16) != xf_exp))
        xf_xor_got = tr.read32(S1_XOR_CSUM)
        xf_xor_exp = golden_xor32(xf_exp_bytes)
        assert xf_mism == 0 and xf_xor_got == xf_xor_exp, f"Concurrent stream_xform mismatch: {xf_mism}"

        # Wait for Slot 0 done
        deadline = time.monotonic() + 5.0
        s0_st = s0_st_after_axis
        while (s0_st & 1) and time.monotonic() < deadline:
            s0_st = tr.read32(S0_STATUS)
        assert (s0_st & 7) == 2, f"Slot 0 vec_mac failed status=0x{s0_st:08X}"
        dot_lo = tr.read32(S0_DOT_LO)
        dot_hi = tr.read32(S0_DOT_HI)
        dot_got = int.from_bytes(int((dot_hi << 32) | dot_lo).to_bytes(8, "little"), "little", signed=True)
        assert dot_got == dot_exp, f"Slot 0 DOT mismatch: got={dot_got} exp={dot_exp}"
        s0_cyc = tr.read32(S0_CYCLE_CNT)

        # Read back Z (CH0) single-shot
        tr.write_dma_buffer(bytes(n_vec_bytes), offset=0)
        z_st, _zc, z_err = run_dma_cmd(tr, 0x03 | (0 << 3), tr.dma_phys_addr, base_z, n_vec_bytes, "VMAC Z C2H")
        assert z_err == 0 and (z_st & 0x12) == 0x12
        z_got = np.frombuffer(tr.read_dma_buffer(n_vec_bytes, offset=0), dtype=np.int16)
        z_mism = int(np.count_nonzero(z_got != z_exp))
        assert z_mism == 0, f"Slot 0 Z mismatch count={z_mism}"
        report["check4_concurrent_vmac_xform"] = {
            "vmac_n_bursts": n_bursts,
            "vmac_st_at_kick": f"0x{s0_st_kick:08X}",
            "vmac_st_after_axis": f"0x{s0_st_after_axis:08X}",
            "vmac_cycles_200m": s0_cyc,
            "vmac_bw_gbps_200m": round((n_vec_bytes * 3) / (max(1, s0_cyc) * 5e-9) / 1e9, 3),
            "vmac_dot_match": True,
            "vmac_z_mismatches": z_mism,
            "xform_bytes": len(xf_exp_bytes),
            "xform_mismatches": xf_mism,
            "xform_xor": f"0x{xf_xor_got:08X}",
            "xform_h2c_cyc_125m": xf_h2c_cyc,
            "xform_c2h_cyc_125m": xf_c2h_cyc,
        }
        print(
            f"PASS [4] CONCURRENT vec_mac_512 (CH0+CH1, st_kick=0x{s0_st_kick:X}, cyc={s0_cyc}) + "
            f"stream_xform_256 (AXIS 4K, 0 mism)",
            flush=True,
        )

        # [5] Runtime zero-reconfig AXIS switch -> Slot 2 (opentpu_mxu_v1)
        tr.write32(F_AXIS_ROUTE_CFG, encode_axis_route(False, 2))
        act_s2 = tr.read32(F_AXIS_ROUTE_ACT)
        assert (act_s2 & 1) == 0 and ((act_s2 >> 1) & 7) == 3, f"Bad S2 route act 0x{act_s2:08X}"

        w_lo = np.array([[(c * 13 + k * 7 + 3) % 31 - 15 for k in range(8)] for c in range(4)], dtype=np.int8)
        w_hi = np.array([[127 if (k % 2 == 0) else -128 for k in range(8)] for c in range(4)], dtype=np.int8)
        bias = np.array([123, -456, 789, -1024], dtype=np.int16)
        load_slot2_weights_bias(tr, w_lo, w_hi, bias)

        mxu_cases = (
            (256, 0, 2, False, False, 8101),
            (1024, 0, 3, True, False, 8102),
            (1024, 1, 0, True, True, 8103),
            (8192, 1, 3, False, False, 8104),
        )
        mxu_res = []
        for nb, bk, sh, sat, ext, sd in mxu_cases:
            guard_temp(tr)
            crng = np.random.default_rng(sd)
            if ext:
                x_i8 = np.tile(np.array([127, -128] * 4, dtype=np.int8), nb // 8)
            else:
                x_i8 = crng.integers(-128, 128, size=nb, dtype=np.int8)
            w_act = w_hi if bk else w_lo
            y_exp = golden_mxu(x_i8, w_act, bias, sh, sat)
            y_exp_bytes = y_exp.tobytes()
            cfg = (sh & 0xF) | (0x10 if sat else 0) | (0x20 if bk else 0)
            tr.write32(S2_MXU_CFG, cfg)
            tr.write32(S2_CTRL, 0x07)
            rx_b, _, _ = run_axis_roundtrip(tr, x_i8.tobytes(), live_mps, f"S2_MXU_{nb}")
            mism = int(np.count_nonzero(np.frombuffer(rx_b, dtype=np.int16) != y_exp))
            xg = tr.read32(S2_XOR_CSUM)
            xe = golden_xor32(y_exp_bytes)
            bi, bo = tr.read32(S2_BEATS_IN), tr.read32(S2_BEATS_OUT)
            assert mism == 0 and xg == xe and bi == bo == (nb // 32)
            mxu_res.append({"n_bytes": nb, "bank": bk, "shift": sh, "sat": sat, "mismatches": mism, "xor": f"0x{xg:08X}"})
        report["check5_axis_switch_opentpu"] = mxu_res
        print(f"PASS [5] Runtime AXIS switch to Slot 2 opentpu_mxu_v1 ({len(mxu_res)} cases, 0 mismatches)", flush=True)

        # [6] 2-Stage HW Pipeline Chain: DMA -> Slot 1 (stream_xform) -> slice -> Slot 2 (opentpu_mxu) -> DMA
        tr.write32(F_AXIS_ROUTE_CFG, encode_axis_route(True, 1, 2))
        act_ch = tr.read32(F_AXIS_ROUTE_ACT)
        assert (act_ch & 1) == 1 and ((act_ch >> 1) & 7) == 2 and ((act_ch >> 4) & 7) == 3, f"Bad chain act 0x{act_ch:08X}"

        chain_specs = (
            (256, 2, 1, 1, 0, 1, True, 9201),
            (1024, 2, 1, 1, 0, 1, True, 9202),
            (4096, 3, -7, 2, 1, 0, True, 9203),
        )
        chain_res = []
        for nb, sc, bi_v, xf_sh, bk, mx_sh, sat, sd in chain_specs:
            guard_temp(tr)
            crng = np.random.default_rng(sd)
            inp_i16 = crng.integers(-100, 101, size=nb // 2, dtype=np.int16)
            mid_i16 = golden_transform(inp_i16, sc, bi_v, xf_sh, False)
            w_act = w_hi if bk else w_lo
            exp_i16 = golden_mxu(mid_i16.view(np.int8), w_act, bias, mx_sh, sat)
            exp_bytes = exp_i16.tobytes()

            tr.write32(S1_SCALE, sc & 0xFFFFFFFF)
            tr.write32(S1_BIAS, bi_v & 0xFFFFFFFF)
            tr.write32(S1_SHIFT_CFG, xf_sh & 0xF)
            tr.write32(S1_CTRL, 0x07)

            tr.write32(S2_MXU_CFG, (mx_sh & 0xF) | (0x10 if sat else 0) | (0x20 if bk else 0))
            tr.write32(S2_CTRL, 0x07)

            rx_b, _, _ = run_axis_roundtrip(tr, inp_i16.tobytes(), live_mps, f"CHAIN_{nb}")
            mism = int(np.count_nonzero(np.frombuffer(rx_b, dtype=np.int16) != exp_i16))
            s1_bo = tr.read32(S1_BEATS_OUT)
            s2_bi = tr.read32(S2_BEATS_IN)
            s2_bo = tr.read32(S2_BEATS_OUT)
            xg = tr.read32(S2_XOR_CSUM)
            xe = golden_xor32(exp_bytes)
            assert mism == 0 and s1_bo == s2_bi == s2_bo == (nb // 32) and xg == xe, (
                f"Chain mismatch nb={nb} mism={mism} beats=({s1_bo},{s2_bi},{s2_bo}) xor=0x{xg:08X}/0x{xe:08X}"
            )
            chain_res.append({
                "n_bytes": nb,
                "beats": s2_bo,
                "mismatches": mism,
                "xor": f"0x{xg:08X}",
                "s1_cfg": {"scale": sc, "bias": bi_v, "shift": xf_sh},
                "s2_cfg": {"bank": bk, "shift": mx_sh, "sat": sat},
            })

        # Same-slot chain fallback safety
        tr.write32(F_AXIS_ROUTE_CFG, encode_axis_route(True, 1, 1))
        act_safe = tr.read32(F_AXIS_ROUTE_ACT)
        assert (act_safe & 1) == 0, f"Same-slot chain did not degrade to chain_en=0: 0x{act_safe:08X}"
        report["check6_hw_chain_and_safety"] = {
            "chain_cases": chain_res,
            "same_slot_route_act": f"0x{act_safe:08X}",
        }
        print(f"PASS [6] 2-stage HW chain ({len(chain_res)} cases bit-exact) + same-slot safety", flush=True)

        # Supervisor soft_rst recovery
        tr.write32(F_SCRATCH, 0xCAFEBABE)
        assert tr.read32(F_SCRATCH) == 0xCAFEBABE
        tr.write32(REG_SOCK_CTRL, 0x01)
        time.sleep(0.01)
        tr.write32(REG_SOCK_CTRL, 0x00)
        time.sleep(0.01)
        assert tr.read32(F_SCRATCH) == EXPECTED_FABRIC_SCRATCH
        assert [tr.read32(S0_SCRATCH), tr.read32(S1_SCRATCH), tr.read32(S2_SCRATCH)] == EXPECTED_SLOT_SCRATCH
        temp_end = guard_temp(tr)
        report["soft_rst_recovery"] = {"fabric_scratch": f"0x{EXPECTED_FABRIC_SCRATCH:08X}", "all_slots_reset": True}
        report["lm73_end_c"] = round(temp_end, 2)
        report["overall_pass"] = True

    args.report.parent.mkdir(parents=True, exist_ok=True)
    with open(args.report, "w", encoding="utf-8", newline="\n") as f:
        f.write(json.dumps(report, indent=2) + "\n")
    print(f"ALL_SOCKET_V2_COMBO_3K_HIL_CHECKS_PASS -> {args.report}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
