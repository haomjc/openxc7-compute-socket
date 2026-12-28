#!/usr/bin/env python3
"""Live Silicon HIL Verification for Compute Socket v1 (opentpu_mxu_v1).

Uses standalone Win32PcieBar0DmaTransport from sibling pcie_transport.py and
DDR3 helpers from sibling hil_verify_vec_mac.py.

NEVER writes BPI Flash. Default report path lives beside this script (never cwd).
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import struct
import sys
import time
import numpy as np

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

from hil_verify_vec_mac import (  # noqa: E402
    REG_CAPS,
    REG_COMPUTE_ID,
    REG_DDR3_STATUS,
    REG_DMA_ID,
    REG_DMA_STATUS,
    REG_MAGIC,
    REG_PCIE_ALIGN_LC,
    REG_PCIE_DCMD,
    REG_PCIE_LSTAT_CMD,
    REG_SOCK_CTRL,
    REG_SOCK_STATUS,
    REG_STATUS,
    DEFAULT_WIN32_DEVICE_PATH,
    Win32PcieBar0DmaTransport,
    guard_temp,
    run_ddr3_regression,
    run_dma_cmd,
)

# Compute Socket v1 Kernel CSR Window (BAR0 0x800..0xFFC -> local 0x000..0x7FC)
SOCK_BASE = 0x800
S_MAGIC = SOCK_BASE + 0x000
S_ABI_VER = SOCK_BASE + 0x004
S_VENDOR_ID = SOCK_BASE + 0x008
S_KERNEL_ID = SOCK_BASE + 0x00C
S_CAP_FLAGS = SOCK_BASE + 0x010
S_CLK_KHZ = SOCK_BASE + 0x014
S_CTRL = SOCK_BASE + 0x018
S_STATUS = SOCK_BASE + 0x01C
S_CYCLE_CNT = SOCK_BASE + 0x020
S_SCRATCH = SOCK_BASE + 0x024
S_MXU_CFG = SOCK_BASE + 0x030
S_BEATS_IN = SOCK_BASE + 0x034
S_BEATS_OUT = SOCK_BASE + 0x038
S_XOR_CSUM = SOCK_BASE + 0x03C
S_W_LO_BASE = SOCK_BASE + 0x040
S_W_HI_BASE = SOCK_BASE + 0x060
S_BIAS_BASE = SOCK_BASE + 0x080

SOC_MAGIC_P8D3 = 0x50384433
DMA_MAGIC_DMA8 = 0x444D4138
EXPECTED_SOCK_MAGIC = 0x534F434B
EXPECTED_ABI_VER = 0x00010000
EXPECTED_VENDOR_ID = 0x4F545055  # "OTPU"
EXPECTED_KERNEL_ID = 0x00040100
EXPECTED_CAP_FLAGS = 0x0000000C  # SOCK_CAP_AXIS256 | SOCK_CAP_DSP48
EXPECTED_CLK_KHZ = 200_000
EXPECTED_SCRATCH_RST = 0x4F545055


def pack_weight_words(weights_4x8: np.ndarray) -> list[int]:
    """Pack signed int8 [4, 8] matrix into 8 u32 CSR words matching otpu_mxu_v1."""
    w = np.asarray(weights_4x8, dtype=np.int8)
    assert w.shape == (4, 8)
    words: list[int] = []
    for c in range(4):
        b = w[c].tobytes()
        words.append(int(struct.unpack("<I", b[0:4])[0]))
        words.append(int(struct.unpack("<I", b[4:8])[0]))
    return words


def golden_xor32(data_bytes: bytes) -> int:
    u32 = np.frombuffer(data_bytes, dtype=np.uint32)
    return int(np.bitwise_xor.reduce(u32))


def golden_mxu(
    x_int8_flat: np.ndarray,
    weights_4x8: np.ndarray,
    bias_4: np.ndarray,
    shift: int,
    sat_en: bool,
) -> np.ndarray:
    """Bit-exact golden model for opentpu_mxu_v1 (4x8 INT8xINT8 -> INT16 epilogue)."""
    x = np.asarray(x_int8_flat, dtype=np.int8).reshape(-1, 8).astype(np.int64)
    w = np.asarray(weights_4x8, dtype=np.int8).reshape(4, 8).astype(np.int64)
    b = np.asarray(bias_4, dtype=np.int16).reshape(1, 4).astype(np.int64)
    dot = x @ w.T  # [N_vec, 4], exact signed <= 24-bit
    assert int(np.max(np.abs(dot))) < (1 << 23), "Unexpected 24-bit accumulator overflow"
    acc = (dot >> int(shift)) + b
    if sat_en:
        acc = np.clip(acc, -32768, 32767)
        return acc.astype(np.int16).reshape(-1)
    wrapped = ((acc + 0x8000) & 0xFFFF) - 0x8000
    return wrapped.astype(np.int16).reshape(-1)


def selftest_model() -> int:
    """Offline self-test verifying packing, shift, saturation, wrap, and XOR."""
    w_lo = np.array(
        [[(c * 13 + k * 7 - 25) for k in range(8)] for c in range(4)], dtype=np.int8
    )
    w_hi = np.array(
        [[127 if (k % 2 == 0) else -128 for k in range(8)] for c in range(4)], dtype=np.int8
    )
    bias = np.array([17, -23, 500, -400], dtype=np.int16)

    # Check word packing order matches tb_opentpu_mxu.v: {w[c][3], w[c][2], w[c][1], w[c][0]}
    words_lo = pack_weight_words(w_lo)
    for c in range(4):
        exp0 = (
            ((int(w_lo[c, 3]) & 0xFF) << 24)
            | ((int(w_lo[c, 2]) & 0xFF) << 16)
            | ((int(w_lo[c, 1]) & 0xFF) << 8)
            | (int(w_lo[c, 0]) & 0xFF)
        )
        exp1 = (
            ((int(w_lo[c, 7]) & 0xFF) << 24)
            | ((int(w_lo[c, 6]) & 0xFF) << 16)
            | ((int(w_lo[c, 5]) & 0xFF) << 8)
            | (int(w_lo[c, 4]) & 0xFF)
        )
        assert words_lo[2 * c] == exp0 and words_lo[2 * c + 1] == exp1

    # Check extreme saturation case matching tb_opentpu_mxu.v tc==2
    x_sat = np.array([(-128 if (k & 1) else 127) for k in range(64)], dtype=np.int8)
    y_sat = golden_mxu(x_sat, w_hi, np.array([0, 0, 0, 0], dtype=np.int16), shift=0, sat_en=True)
    # Each dot = 4*127*127 + 4*(-128)*(-128) = 130052 > 32767 -> saturates to 32767
    assert np.all(y_sat == 32767), f"Unexpected sat output: {y_sat[:8]}"

    # Check negative saturation
    w_neg = np.array([[-127 if (k % 2 == 0) else 127 for k in range(8)] for c in range(4)], dtype=np.int8)
    y_nsat = golden_mxu(x_sat, w_neg, np.array([0, 0, 0, 0], dtype=np.int16), shift=0, sat_en=True)
    assert np.all(y_nsat == -32768)

    # Check wrap mode + shift + signed bias
    rng = np.random.default_rng(42)
    x_rnd = rng.integers(-99, 100, size=64, dtype=np.int8)
    y_wrap = golden_mxu(x_rnd, w_lo, bias, shift=2, sat_en=False)
    # Scalar reference check
    for v in range(8):
        for c in range(4):
            dot = sum(int(x_rnd[8 * v + k]) * int(w_lo[c, k]) for k in range(8))
            acc = (dot >> 2) + int(bias[c])
            exp = ((acc + 0x8000) & 0xFFFF) - 0x8000
            assert int(y_wrap[4 * v + c]) == exp

    xor_val = golden_xor32(y_wrap.tobytes())
    assert isinstance(xor_val, int) and 0 <= xor_val <= 0xFFFFFFFF
    print(f"OPENTPU_GOLDEN_SELFTEST_PASS sat=OK nsat=OK wrap=OK xor=0x{xor_val:08X}")
    return 0


def load_weights_and_bias(
    tr: Win32PcieBar0DmaTransport,
    w_lo: np.ndarray,
    w_hi: np.ndarray,
    bias: np.ndarray,
) -> None:
    lo_words = pack_weight_words(w_lo)
    hi_words = pack_weight_words(w_hi)
    for i, wd in enumerate(lo_words):
        tr.write32(S_W_LO_BASE + i * 4, wd)
        got = tr.read32(S_W_LO_BASE + i * 4)
        assert got == wd, f"W_LO[{i}] mismatch: wrote 0x{wd:08X} read 0x{got:08X}"
    for i, wd in enumerate(hi_words):
        tr.write32(S_W_HI_BASE + i * 4, wd)
        got = tr.read32(S_W_HI_BASE + i * 4)
        assert got == wd, f"W_HI[{i}] mismatch: wrote 0x{wd:08X} read 0x{got:08X}"
    for c in range(4):
        wd = int(np.int16(bias[c])) & 0xFFFFFFFF
        tr.write32(S_BIAS_BASE + c * 4, wd)
        got = tr.read32(S_BIAS_BASE + c * 4)
        assert got == wd, f"BIAS[{c}] mismatch: wrote 0x{wd:08X} read 0x{got:08X}"


def run_mxu_case(
    tr: Win32PcieBar0DmaTransport,
    n_bytes: int,
    w_lo: np.ndarray,
    w_hi: np.ndarray,
    bias: np.ndarray,
    bank_sel: int,
    shift: int,
    sat_en: bool,
    live_mps: int,
    seed: int,
    extreme_sat: bool = False,
) -> dict:
    assert 0 < n_bytes <= 12288 and (n_bytes % 128) == 0, f"Unsafe stream burst size {n_bytes}"
    guard_temp(tr)

    if extreme_sat:
        x_inp = np.array([(-128 if (k & 1) else 127) for k in range(n_bytes)], dtype=np.int8)
    else:
        rng = np.random.default_rng(seed)
        x_inp = rng.integers(-100, 100, size=n_bytes, dtype=np.int8)

    w_sel = w_hi if bank_sel else w_lo
    exp = golden_mxu(x_inp, w_sel, bias, shift, sat_en)
    exp_bytes = exp.tobytes()
    assert len(exp_bytes) == n_bytes
    exp_xor = golden_xor32(exp_bytes)

    dst_off = n_bytes
    tr.write_dma_buffer(x_inp.tobytes(), offset=0)
    tr.write_dma_buffer(bytes(n_bytes), offset=dst_off)

    cfg = (shift & 0xF) | (0x10 if sat_en else 0x00) | (0x20 if bank_sel else 0x00)
    tr.write32(S_MXU_CFG, cfg)
    tr.write32(S_CTRL, 0x07)  # STREAM_EN | CLR_STATS | CLR_DONE

    h_src_base = tr.dma_phys_addr
    h2c_chunk = 128 if live_mps == 128 else n_bytes
    h2c_cyc_total = 0
    h2c_err_total = 0
    h2c_st = 0
    for off in range(0, n_bytes, h2c_chunk):
        st, cyc, err = run_dma_cmd(tr, 0x81, h_src_base + off, 0, h2c_chunk, f"OTPU H2C {n_bytes}@{off}")
        h2c_st = st
        h2c_cyc_total += cyc
        h2c_err_total += err

    h_dst = tr.dma_phys_addr + dst_off
    c2h_st, c2h_cyc, c2h_err = run_dma_cmd(tr, 0x83, h_dst, 0, n_bytes, f"OTPU C2H {n_bytes}")

    rx = np.frombuffer(tr.read_dma_buffer(n_bytes, offset=dst_off), dtype=np.int16)
    bad_idx = np.nonzero(rx != exp)[0]
    mism = int(bad_idx.size)
    first_bad = None
    if mism > 0:
        i0 = int(bad_idx[0])
        first_bad = {"out_idx": i0, "exp": int(exp[i0]), "got": int(rx[i0])}

    beats_in = tr.read32(S_BEATS_IN)
    beats_out = tr.read32(S_BEATS_OUT)
    xor_got = tr.read32(S_XOR_CSUM)
    k_cycles = tr.read32(S_CYCLE_CNT)
    k_status = tr.read32(S_STATUS)
    exp_beats = n_bytes // 32

    res = {
        "n_bytes": n_bytes,
        "h2c_chunk_bytes": h2c_chunk,
        "bank_sel": bank_sel,
        "shift": shift,
        "sat_en": sat_en,
        "extreme_sat": extreme_sat,
        "h2c_status": f"0x{h2c_st:08X}",
        "h2c_cyc_125m": h2c_cyc_total,
        "h2c_err": h2c_err_total,
        "c2h_status": f"0x{c2h_st:08X}",
        "c2h_cyc_125m": c2h_cyc,
        "c2h_err": c2h_err,
        "lane_mismatches": mism,
        "first_bad": first_bad,
        "beats_in": beats_in,
        "beats_out": beats_out,
        "xor_exp": f"0x{exp_xor:08X}",
        "xor_got": f"0x{xor_got:08X}",
        "kernel_cycles_200m": k_cycles,
        "kernel_status": f"0x{k_status:08X}",
    }
    assert mism == 0, f"OTPU DATA MISMATCH: {res}"
    assert h2c_err_total == 0 and c2h_err == 0, f"OTPU DMA ERROR: {res}"
    assert beats_in == exp_beats and beats_out == exp_beats, f"OTPU BEAT COUNT MISMATCH: {res}"
    assert xor_got == exp_xor, f"OTPU XOR MISMATCH: {res}"
    assert k_cycles > 0, f"OTPU CYCLE_CNT == 0: {res}"
    return res


def main() -> int:
    ap = argparse.ArgumentParser(description="Live silicon HIL verification for opentpu_mxu_v1")
    ap.add_argument(
        "--report",
        type=Path,
        default=THIS_DIR / "hil_opentpu_mxu_report.json",
        help="Path to write JSON HIL report (default: beside this script)",
    )
    ap.add_argument(
        "--selftest-model",
        action="store_true",
        help="Run offline golden-model self-test without opening PCIe device",
    )
    args = ap.parse_args()

    if args.selftest_model:
        return selftest_model()

    report: dict = {"timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "device": DEFAULT_WIN32_DEVICE_PATH}
    with Win32PcieBar0DmaTransport() as tr:
        temp0 = guard_temp(tr)
        info = tr.get_info()
        magic = tr.read32(REG_MAGIC)
        assert magic == SOC_MAGIC_P8D3, f"Unexpected shell magic 0x{magic:08X}"
        dma_id = tr.read32(REG_DMA_ID)
        assert dma_id == DMA_MAGIC_DMA8, f"Unexpected DMA magic 0x{dma_id:08X}"
        comp_id = tr.read32(REG_COMPUTE_ID)
        assert comp_id == EXPECTED_SOCK_MAGIC, f"Unexpected compute ID 0x{comp_id:08X}"

        lstat = tr.read32(REG_PCIE_LSTAT_CMD)
        dcmd = tr.read32(REG_PCIE_DCMD)
        align = tr.read32(REG_PCIE_ALIGN_LC)
        live_mps = 128 << ((dcmd >> 5) & 0x7)
        live_mrrs = 128 << ((dcmd >> 12) & 0x7)
        report["shell"] = {
            "pci_info": info,
            "magic": f"0x{magic:08X}",
            "caps": f"0x{tr.read32(REG_CAPS):08X}",
            "status": f"0x{tr.read32(REG_STATUS):08X}",
            "ddr3_status": f"0x{tr.read32(REG_DDR3_STATUS):08X}",
            "dma_id": f"0x{dma_id:08X}",
            "dma_status": f"0x{tr.read32(REG_DMA_STATUS):08X}",
            "compute_id": f"0x{comp_id:08X}",
            "sock_ctrl": f"0x{tr.read32(REG_SOCK_CTRL):08X}",
            "sock_status": f"0x{tr.read32(REG_SOCK_STATUS):08X}",
            "pcie_link": {
                "cfg_lstatus_hex": f"0x{lstat & 0xFFFF:04X}",
                "cfg_dcommand_hex": f"0x{dcmd & 0xFFFF:04X}",
                "live_mps_bytes": live_mps,
                "live_mrrs_bytes": live_mrrs,
                "rxchanisaligned_hex": f"0x{align & 0xFF:02X}",
            },
            "lm73_start_c": round(temp0, 2),
        }

        # Plane 0 Discovery
        sm = tr.read32(S_MAGIC)
        abi = tr.read32(S_ABI_VER)
        vid = tr.read32(S_VENDOR_ID)
        kid = tr.read32(S_KERNEL_ID)
        cap = tr.read32(S_CAP_FLAGS)
        khz = tr.read32(S_CLK_KHZ)
        sc0 = tr.read32(S_SCRATCH)
        assert sm == EXPECTED_SOCK_MAGIC, f"S_MAGIC=0x{sm:08X}"
        assert abi == EXPECTED_ABI_VER, f"S_ABI_VER=0x{abi:08X}"
        assert vid == EXPECTED_VENDOR_ID, f"S_VENDOR_ID=0x{vid:08X}"
        assert kid == EXPECTED_KERNEL_ID, f"S_KERNEL_ID=0x{kid:08X}"
        assert cap == EXPECTED_CAP_FLAGS, f"S_CAP_FLAGS=0x{cap:08X}"
        assert khz == EXPECTED_CLK_KHZ, f"S_CLK_KHZ={khz}"
        assert sc0 == EXPECTED_SCRATCH_RST, f"S_SCRATCH=0x{sc0:08X}"
        tr.write32(S_SCRATCH, 0xA55A5055)
        assert tr.read32(S_SCRATCH) == 0xA55A5055
        report["socket_discovery"] = {
            "magic": f"0x{sm:08X}",
            "abi_ver": f"0x{abi:08X}",
            "vendor_id": f"0x{vid:08X}",
            "kernel_id": f"0x{kid:08X}",
            "cap_flags": f"0x{cap:08X}",
            "clk_khz": khz,
            "scratch_default": f"0x{sc0:08X}",
            "scratch_rw": "0xA55A5055",
        }
        print(
            f"PASS Plane 0 discovery OTPU (live_mps={live_mps}B live_mrrs={live_mrrs}B lstatus=0x{lstat & 0xFFFF:04X})",
            flush=True,
        )

        # Dual-bank weights + signed biases
        w_lo = np.array(
            [[((c * 19 + k * 11 + 5) % 199) - 99 for k in range(8)] for c in range(4)],
            dtype=np.int8,
        )
        w_hi = np.array(
            [[127 if (k % 2 == 0) else -128 for k in range(8)] for c in range(4)],
            dtype=np.int8,
        )
        bias = np.array([123, -456, 789, -1024], dtype=np.int16)
        load_weights_and_bias(tr, w_lo, w_hi, bias)
        print("PASS Dual-bank weight & bias CSR write/readback", flush=True)

        # Plane 3 AXIS-256 openTPU 4x8 Systolic MXU sweep
        cases = (
            (128, 0, 0, False, False, 7001),
            (256, 0, 2, False, False, 7002),
            (1024, 0, 3, True, False, 7003),
            (4096, 0, 1, False, False, 7004),
            (128, 1, 0, True, True, 7005),    # extreme INT8xINT8 positive saturation -> 32767
            (1024, 1, 0, True, True, 7006),
            (256, 1, 2, False, False, 7007),  # bank 1 wrap mode
            (4096, 1, 4, True, False, 7008),
            (8192, 0, 2, True, False, 7009),
            (12288, 1, 3, False, False, 7010),
        )
        sweep_res = []
        for nb, bk, sh, sat, ext, sd in cases:
            r = run_mxu_case(tr, nb, w_lo, w_hi, bias, bk, sh, sat, live_mps, sd, extreme_sat=ext)
            sweep_res.append(r)
        report["opentpu_mxu_sweep"] = sweep_res
        print(f"PASS Plane 3 openTPU 4x8 systolic MXU sweep ({len(sweep_res)} cases, 0 mismatches)", flush=True)

        # DDR3-1066 ECC regression
        ddr_res = [
            run_ddr3_regression(tr, 65536, 0x010000, live_mps, 1001),
            run_ddr3_regression(tr, 1048576, 0x040000, live_mps, 1002),
        ]
        report["ddr3_regression"] = ddr_res
        print(
            f"PASS DDR3-1066 ECC regression (64K+1M, 1M C2H={ddr_res[1]['c2h_gbps_125mhz_single_shot']} GB/s)",
            flush=True,
        )

        # Supervisor soft_rst recovery
        tr.write32(S_SCRATCH, 0x2468ACE0)
        assert tr.read32(S_SCRATCH) == 0x2468ACE0
        tr.write32(REG_SOCK_CTRL, 0x01)
        time.sleep(0.01)
        tr.write32(REG_SOCK_CTRL, 0x00)
        time.sleep(0.01)
        sc_after = tr.read32(S_SCRATCH)
        assert sc_after == EXPECTED_SCRATCH_RST, f"soft_rst failed: SCRATCH=0x{sc_after:08X}"
        load_weights_and_bias(tr, w_lo, w_hi, bias)
        post_rst = run_mxu_case(tr, 4096, w_lo, w_hi, bias, 1, 1, True, live_mps, 9876, extreme_sat=False)
        report["soft_rst_recovery"] = {"scratch_after_rst": f"0x{sc_after:08X}", "post_rst_4k": post_rst}
        print("PASS Supervisor soft_rst recovery + post-reset 4 KiB MXU transform", flush=True)

        temp_end = guard_temp(tr)
        report["lm73_end_c"] = round(temp_end, 2)
        report["overall_pass"] = True

    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"ALL_OPENTPU_MXU_HIL_CHECKS_PASS -> {args.report}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
