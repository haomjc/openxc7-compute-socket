#!/usr/bin/env python3
"""Live Silicon 3-Kernel Heterogeneous X1Y2 DPR HIL & 30-Swap Endurance Test.

Chains 3 genuinely different compute kernels inside one 2,868-frame X1Y2 PR window
(BT=0 col 62..122 + BT=1 col 6..11, 1,159,672 B per partial bitstream) with zero JTAG:
  1. riscv_vex_dpr_v1      (KID=0x52563332): RV32IM VexRiscv_Full CPU @ 100 MHz
  2. vec_mac_ch0_dsp48_v1  (KID=0xD0C00048): 48-DSP48E1 512-bit CH0 vector MAC accelerator
  3. pr_ch0_xor_v1         (KID=0xD0B00102): 512-bit CH0 streaming XOR reader

Cross-kernel DDR3 handoff:
  - 48-DSP MAC computes Z[k] = (X[k]*ALPHA + Y[k]*BETA) >>> SHIFT over 256 bursts (16 KiB)
    and writes Z to CH0[0x18000] alongside exact signed 64-bit DOT_ACC.
  - Hot-swap to pr_ch0_xor_v1 reads Z directly from CH0[0x18000] and validates the hardware
    512-bit XOR digest, FIRST_WORD, and LAST_WORD against host truth.
  - Hot-swap to riscv_vex_dpr_v1 boots C firmware from CH0[0x0000] ("HELLO YPCB RV32 OK\\n",
    0x9B497EAA).
  - Enforces 1 MiB CH0+CH1 persistence, ECC=0/0/0/0, and LM73 < 70.0 C across all 30 swaps.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import struct
import sys
import time
from typing import Any

THIS_DIR = Path(__file__).resolve().parent
for _p in (str(THIS_DIR), str(THIS_DIR.parent / "tools")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from pcie_transport import DEFAULT_WIN32_DEVICE_PATH, create_pcie_transport  # noqa: E402
from hil_verify_vec_mac import (  # noqa: E402
    REG_DDR3_STATUS,
    REG_MAGIC,
    S_CTRL,
    S_STATUS,
    clear_ecc_counters,
    dma_c2h_ch,
    dma_h2c_ch,
    guard_temp,
    read_lm73_c,
)
from hil_verify_riscv_dpr import (  # noqa: E402
    FW_DDR_BYTE_ADDR,
    FW_PAD_BYTES,
    KID_RV32,
    KID_XOR,
    PERSIST_BYTE_ADDR,
    THERMAL_LIMIT_C,
    XOR_BASE_BURST,
    XOR_BEATS_DONE,
    XOR_DIGEST,
    XOR_FIRST_WORD,
    XOR_LAST_WORD,
    XOR_N_BURSTS,
    assert_ecc_zero,
    icap_clear_fifos,
    icap_wait_idle,
    icap_write_words_batched,
    load_partial_words,
    pulse_kernel_soft_reset,
    run_rv32_boot_test,
    set_pr_decouple,
    verify_header,
    verify_x1y2_icap_and_firewall,
)
from pcie_update_and_boot import write_text_buffered  # noqa: E402

KID_DSP48 = 0xD0C00048
DSP_BASE_X = 0x840
DSP_BASE_Y = 0x844
DSP_BASE_Z = 0x848
DSP_N_BURSTS = 0x84C
DSP_ALPHA = 0x850
DSP_BETA = 0x854
DSP_SHIFT = 0x858
DSP_DOT_LO = 0x85C
DSP_DOT_HI = 0x860
DSP_BEATS_DONE = 0x864

ARENA_ZERO_BYTES = 256 * 1024
VEC_X_BYTE_ADDR = 0x0001_0000
VEC_Y_BYTE_ADDR = 0x0001_4000
VEC_Z_BYTE_ADDR = 0x0001_8000
VEC_N_BURSTS = 256
VEC_ALPHA = -5
VEC_BETA = 7
VEC_SHIFT = 3


def make_mac_vectors(
    n_bursts: int,
    alpha: int,
    beta: int,
    shift: int,
) -> tuple[bytes, bytes, bytes, int, int, int, int]:
    """Return (x_bytes, y_bytes, exp_z_bytes, exp_dot_s64, exp_xor, exp_first, exp_last)."""
    xb = bytearray(n_bursts * 64)
    yb = bytearray(n_bursts * 64)
    zb = bytearray(n_bursts * 64)
    exp_dot = 0
    for b in range(n_bursts):
        for k in range(32):
            xv = (((b * 73 + k * 29 + 17) & 0x01FF) - 256)
            yv = (((b * 41 - k * 31 + 109) & 0x01FF) - 256)
            prod = xv * alpha + yv * beta
            zv = prod >> shift
            if zv < -32768 or zv > 32767:
                raise OverflowError(f"z overflow at b={b} k={k}: {zv}")
            struct.pack_into("<h", xb, b * 64 + k * 2, xv)
            struct.pack_into("<h", yb, b * 64 + k * 2, yv)
            struct.pack_into("<h", zb, b * 64 + k * 2, zv)
            exp_dot += xv * yv

    exp_xor = 0
    for off in range(0, len(zb), 4):
        exp_xor ^= struct.unpack_from("<I", zb, off)[0]
    exp_first = struct.unpack_from("<I", zb, 0)[0]
    exp_last = struct.unpack_from("<I", zb, (n_bursts - 1) * 64)[0]
    return bytes(xb), bytes(yb), bytes(zb), exp_dot, exp_xor, exp_first, exp_last


def swap_partial(tr: Any, words: list[int], label: str) -> float:
    set_pr_decouple(tr, True)
    icap_clear_fifos(tr, fw_en=True, clear_rx=True)
    stream_s = icap_write_words_batched(tr, words)
    st = icap_wait_idle(tr)
    if st & (1 << 3):
        raise RuntimeError(f"Swap {label} blocked by firewall! status=0x{st:08X}")
    icap_clear_fifos(tr, fw_en=True, clear_rx=False)
    set_pr_decouple(tr, False)
    pulse_kernel_soft_reset(tr)
    return stream_s


def run_dsp48_mac_test(
    tr: Any,
    exp_z: bytes,
    exp_dot: int,
    label: str,
    *,
    verify_full_z: bool = True,
) -> dict[str, Any]:
    verify_header(tr, KID_DSP48, label)
    # Clear Z region before run so each cycle proves fresh DSP48 writeback
    tr.write_dma_buffer(bytes(len(exp_z)), 0)
    dma_h2c_ch(tr, 0, 0, VEC_Z_BYTE_ADDR // 64, len(exp_z), 256, f"{label}_clr_z")

    tr.write32(DSP_BASE_X, VEC_X_BYTE_ADDR // 64)
    tr.write32(DSP_BASE_Y, VEC_Y_BYTE_ADDR // 64)
    tr.write32(DSP_BASE_Z, VEC_Z_BYTE_ADDR // 64)
    tr.write32(DSP_N_BURSTS, VEC_N_BURSTS)
    tr.write32(DSP_ALPHA, VEC_ALPHA & 0xFFFFFFFF)
    tr.write32(DSP_BETA, VEC_BETA & 0xFFFFFFFF)
    tr.write32(DSP_SHIFT, VEC_SHIFT)
    t0 = time.perf_counter()
    tr.write32(S_CTRL, 0x5)
    deadline = time.monotonic() + 2.0
    st = 0
    while time.monotonic() < deadline:
        st = tr.read32(S_STATUS)
        if st & 0x2:
            break
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    if (st & 0x2) == 0 or (st & 0x4) != 0:
        raise RuntimeError(f"[{label}] DSP48 MAC failed: status=0x{st:08X}")
    lo = tr.read32(DSP_DOT_LO)
    hi = tr.read32(DSP_DOT_HI)
    beats = tr.read32(DSP_BEATS_DONE)
    got_dot = struct.unpack("<q", struct.pack("<II", lo, hi))[0]
    if beats != VEC_N_BURSTS or got_dot != exp_dot:
        raise RuntimeError(f"[{label}] DSP48 mismatch: beats={beats} dot={got_dot} (exp {exp_dot})")
    if verify_full_z:
        tr.write_dma_buffer(bytes(len(exp_z)), 0)
        dma_c2h_ch(tr, 0, 0, VEC_Z_BYTE_ADDR // 64, len(exp_z), f"{label}_chk_z")
        got_z = tr.read_dma_buffer(len(exp_z), 0)
        if got_z != exp_z:
            raise RuntimeError(f"[{label}] DSP48 16 KiB Z output mismatch!")
    return {
        "kernel_id": f"0x{KID_DSP48:08X}",
        "beats_done": int(beats),
        "dot_acc": int(got_dot),
        "z_bytes_verified": len(exp_z) if verify_full_z else 0,
        "elapsed_ms": round(elapsed_ms, 2),
    }


def run_xor_handoff_test(
    tr: Any,
    exp_xor: int,
    exp_first: int,
    exp_last: int,
    label: str,
) -> dict[str, Any]:
    verify_header(tr, KID_XOR, label)
    tr.write32(XOR_BASE_BURST, VEC_Z_BYTE_ADDR // 64)
    tr.write32(XOR_N_BURSTS, VEC_N_BURSTS)
    tr.write32(S_CTRL, 0x5)
    deadline = time.monotonic() + 2.0
    st = 0
    while time.monotonic() < deadline:
        st = tr.read32(S_STATUS)
        if st & 0x2:
            break
    if (st & 0x2) == 0 or (st & 0x4) != 0:
        raise RuntimeError(f"[{label}] XOR handoff failed: status=0x{st:08X}")
    got_xor = tr.read32(XOR_DIGEST)
    got_first = tr.read32(XOR_FIRST_WORD)
    got_last = tr.read32(XOR_LAST_WORD)
    beats = tr.read32(XOR_BEATS_DONE)
    if (got_xor, got_first, got_last, beats) != (exp_xor, exp_first, exp_last, VEC_N_BURSTS):
        raise RuntimeError(
            f"[{label}] XOR handoff mismatch: xor=0x{got_xor:08X}(exp 0x{exp_xor:08X}) "
            f"first=0x{got_first:08X}(exp 0x{exp_first:08X}) "
            f"last=0x{got_last:08X}(exp 0x{exp_last:08X}) beats={beats}"
        )
    return {
        "kernel_id": f"0x{KID_XOR:08X}",
        "handoff_xor_digest": f"0x{got_xor:08X}",
        "handoff_first_word": f"0x{got_first:08X}",
        "handoff_last_word": f"0x{got_last:08X}",
        "beats_done": int(beats),
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Live 3-kernel heterogeneous X1Y2 DPR HIL (30 swaps)")
    ap.add_argument("--device", default=DEFAULT_WIN32_DEVICE_PATH, help="Win32 device path or Linux PCI BDF")
    ap.add_argument("--backend", choices=("auto", "win32", "vfio", "sysfs"), default="auto")
    ap.add_argument("--partial-rv32", type=Path, required=True)
    ap.add_argument("--partial-dsp48", type=Path, required=True)
    ap.add_argument("--partial-xor", type=Path, required=True)
    ap.add_argument("--fw-bin", type=Path, required=True)
    ap.add_argument("--cycles", type=int, default=10, help="3-kernel cycles (3 swaps per cycle -> 10 = 30 swaps)")
    ap.add_argument("--persist-bytes", type=int, default=1 * 1024 * 1024)
    ap.add_argument("--out-json", type=Path, default=None)
    args = ap.parse_args(argv)

    words_rv32, crc_rv32, sha_rv32 = load_partial_words(args.partial_rv32)
    words_dsp, crc_dsp, sha_dsp = load_partial_words(args.partial_dsp48)
    words_xor, crc_xor, sha_xor = load_partial_words(args.partial_xor)
    fw_raw = args.fw_bin.read_bytes()
    fw_padded = fw_raw + bytes(FW_PAD_BYTES - len(fw_raw))
    x_bytes, y_bytes, exp_z, exp_dot, exp_xor, exp_first, exp_last = make_mac_vectors(
        VEC_N_BURSTS, VEC_ALPHA, VEC_BETA, VEC_SHIFT
    )
    p_bytes = int(args.persist_bytes)
    pat_c0 = bytes((i * 131 + 0x17) & 0xFF for i in range(p_bytes))
    pat_c1 = bytes((i * 197 + 0x9B) & 0xFF for i in range(p_bytes))

    with create_pcie_transport(args.device, backend=args.backend) as tr:
        t0 = guard_temp(tr, THERMAL_LIMIT_C)
        clear_ecc_counters(tr)
        report: dict[str, Any] = {
            "device": args.device,
            "magic": f"0x{tr.read32(REG_MAGIC):08X}",
            "ddr3_status": f"0x{tr.read32(REG_DDR3_STATUS):08X}",
            "temp_start_c": round(t0, 2),
            "cycles": args.cycles,
            "total_swaps_planned": args.cycles * 3,
            "partials": {
                "rv32": {"words": len(words_rv32), "crc32c": f"0x{crc_rv32:08X}", "sha256": sha_rv32},
                "dsp48": {"words": len(words_dsp), "crc32c": f"0x{crc_dsp:08X}", "sha256": sha_dsp},
                "xor": {"words": len(words_xor), "crc32c": f"0x{crc_xor:08X}", "sha256": sha_xor},
            },
            "mac_truth": {
                "n_bursts": VEC_N_BURSTS,
                "alpha": VEC_ALPHA,
                "beta": VEC_BETA,
                "shift": VEC_SHIFT,
                "dot_acc": exp_dot,
                "z_xor_digest": f"0x{exp_xor:08X}",
            },
        }
        report["icap_firewall"] = verify_x1y2_icap_and_firewall(tr)

        # Pre-zero 256 KiB CH0 scratchpad so all RMW/stack/vector ECC syndromes are valid
        tr.write_dma_buffer(bytes(ARENA_ZERO_BYTES), 0)
        dma_h2c_ch(tr, 0, 0, 0, ARENA_ZERO_BYTES, 256, "zero_arena_256k")
        tr.write_dma_buffer(pat_c0, 0)
        dma_h2c_ch(tr, 0, 0, PERSIST_BYTE_ADDR // 64, p_bytes, 256, "prefill_c0")
        tr.write_dma_buffer(pat_c1, 0)
        dma_h2c_ch(tr, 1, 0, PERSIST_BYTE_ADDR // 64, p_bytes, 256, "prefill_c1")
        tr.write_dma_buffer(fw_padded, 0)
        dma_h2c_ch(tr, 0, 0, FW_DDR_BYTE_ADDR // 64, len(fw_padded), 256, "prefill_fw")
        tr.write_dma_buffer(x_bytes, 0)
        dma_h2c_ch(tr, 0, 0, VEC_X_BYTE_ADDR // 64, len(x_bytes), 256, "prefill_x")
        tr.write_dma_buffer(y_bytes, 0)
        dma_h2c_ch(tr, 0, 0, VEC_Y_BYTE_ADDR // 64, len(y_bytes), 256, "prefill_y")
        assert_ecc_zero(tr, "prefill")

        # Initial resident RV32 check
        report["initial_rv32"] = run_rv32_boot_test(tr, "initial_rv32")
        assert_ecc_zero(tr, "initial_rv32")

        swap_ms: list[float] = []
        temps_c: list[float] = [t0]
        swap_log: list[dict[str, Any]] = []
        s_num = 0
        for cyc in range(args.cycles):
            chk_ddr = cyc in (0, args.cycles // 2, args.cycles - 1)
            # 1) RV32 -> vec_mac_ch0_dsp48_v1
            s_num += 1
            tc = guard_temp(tr, THERMAL_LIMIT_C)
            temps_c.append(tc)
            dt_s = swap_partial(tr, words_dsp, f"s{s_num}_dsp48")
            swap_ms.append(dt_s * 1000.0)
            kres = run_dsp48_mac_test(tr, exp_z, exp_dot, f"s{s_num}_dsp48", verify_full_z=chk_ddr)
            assert_ecc_zero(tr, f"s{s_num}_dsp48")
            swap_log.append({"swap": s_num, "cycle": cyc + 1, "target": "vec_mac_ch0_dsp48_v1", "stream_ms": round(dt_s * 1000.0, 2), "temp_c": round(tc, 2), **kres})

            # 2) vec_mac_ch0_dsp48_v1 -> pr_ch0_xor_v1 (cross-kernel DDR3 handoff on Z)
            s_num += 1
            tc = guard_temp(tr, THERMAL_LIMIT_C)
            temps_c.append(tc)
            dt_s = swap_partial(tr, words_xor, f"s{s_num}_xor")
            swap_ms.append(dt_s * 1000.0)
            kres = run_xor_handoff_test(tr, exp_xor, exp_first, exp_last, f"s{s_num}_xor")
            assert_ecc_zero(tr, f"s{s_num}_xor")
            swap_log.append({"swap": s_num, "cycle": cyc + 1, "target": "pr_ch0_xor_v1", "stream_ms": round(dt_s * 1000.0, 2), "temp_c": round(tc, 2), **kres})

            # 3) pr_ch0_xor_v1 -> riscv_vex_dpr_v1
            s_num += 1
            tc = guard_temp(tr, THERMAL_LIMIT_C)
            temps_c.append(tc)
            dt_s = swap_partial(tr, words_rv32, f"s{s_num}_rv32")
            swap_ms.append(dt_s * 1000.0)
            kres = run_rv32_boot_test(tr, f"s{s_num}_rv32")
            ddr_ok = False
            if chk_ddr:
                tr.write_dma_buffer(bytes(p_bytes), 0)
                dma_c2h_ch(tr, 0, 0, PERSIST_BYTE_ADDR // 64, p_bytes, f"chk_c0_cyc{cyc + 1}")
                if tr.read_dma_buffer(p_bytes, 0) != pat_c0:
                    raise RuntimeError(f"CH0 persistence failed at cycle {cyc + 1}")
                tr.write_dma_buffer(bytes(p_bytes), 0)
                dma_c2h_ch(tr, 1, 0, PERSIST_BYTE_ADDR // 64, p_bytes, f"chk_c1_cyc{cyc + 1}")
                if tr.read_dma_buffer(p_bytes, 0) != pat_c1:
                    raise RuntimeError(f"CH1 persistence failed at cycle {cyc + 1}")
                ddr_ok = True
            assert_ecc_zero(tr, f"s{s_num}_rv32")
            swap_log.append({"swap": s_num, "cycle": cyc + 1, "target": "riscv_vex_dpr_v1", "stream_ms": round(dt_s * 1000.0, 2), "temp_c": round(tc, 2), "ddr_verified": ddr_ok, **kres})

        report["swaps_passed"] = len(swap_log)
        report["swap_ms_min"] = round(min(swap_ms), 2)
        report["swap_ms_max"] = round(max(swap_ms), 2)
        report["swap_ms_avg"] = round(sum(swap_ms) / len(swap_ms), 2)
        report["temp_min_c"] = round(min(temps_c), 2)
        report["temp_max_c"] = round(max(temps_c), 2)
        report["temp_end_c"] = round(read_lm73_c(tr), 2)
        report["ecc_final"] = assert_ecc_zero(tr, "final")
        report["persist_bytes_per_channel"] = p_bytes
        report["swap_log"] = swap_log
        report["status"] = "ALL_PASS"

        out_txt = json.dumps(report, indent=2) + "\n"
        if args.out_json:
            write_text_buffered(args.out_json, out_txt)
        print(json.dumps({k: v for k, v in report.items() if k != "swap_log"}, indent=2))
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
