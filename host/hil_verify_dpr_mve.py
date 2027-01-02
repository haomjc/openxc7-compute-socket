#!/usr/bin/env python3
"""Live Silicon HIL Verification for Track 2 (DCMD Auto-Restore + MPS=128B Fallback)
and Track 3 (ICAPE2 Readback, Hardware FAR/Command Firewall, and 10x Live A<->B DPR Swap).

Uses vendor-neutral host/pcie_transport.py (win32 / vfio / sysfs) with zero JTAG.
Enforces LM73 < 70.0 C, 0 PCIe link drops, 0 DDR3 mismatches, and ECC=0/0/0/0.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import struct
import sys
import time
from typing import Any

import numpy as np

THIS_DIR = Path(__file__).resolve().parent
REPO_ROOT = THIS_DIR.parent
TOOLS_DIR = REPO_ROOT / "tools"
for _p in (str(THIS_DIR), str(TOOLS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import gen_partial_bit as gpb  # noqa: E402
from pcie_transport import DEFAULT_WIN32_DEVICE_PATH, create_pcie_transport  # noqa: E402
from hil_verify_vec_mac import (  # noqa: E402
    REG_C0_DED_CNT,
    REG_C0_SEC_CNT,
    REG_C1_DED_CNT,
    REG_C1_SEC_CNT,
    REG_DDR3_STATUS,
    REG_MAGIC,
    REG_PCIE_DCMD,
    REG_SOCK_CTRL,
    REG_SOCK_STATUS,
    S_ABI_VER,
    S_CTRL,
    S_KERNEL_ID,
    S_MAGIC,
    S_SCRATCH,
    S_STATUS,
    S_VENDOR_ID,
    clear_ecc_counters,
    dma_c2h_ch,
    dma_h2c_ch,
    guard_temp,
    read_lm73_c,
)
from pcie_update_and_boot import (  # noqa: E402
    EXPECTED_SOCK_MAGIC,
    PCIE_DCMD_RESTORE_KEY,
    REG_PCIE_DCMD_RESTORE,
    compute_xilinx_7s_crc,
    read_bytes_buffered,
    restore_ep_dcmd_if_supported,
    write_text_buffered,
)

# ICAPE2 DPR CSR offsets (BAR0 0x32C..0x33C)
REG_ICAP_DATA = 0x32C
REG_ICAP_DPR_CTRL = 0x330
REG_ICAP_DPR_STATUS = 0x334
REG_ICAP_DPR_WIN = 0x338
REG_ICAP_DPR_LAST_RD = 0x33C

# REG_ICAP_DPR_CTRL bitfields
DPR_CTRL_TX_CLR = 1 << 0
DPR_CTRL_RX_CLR = 1 << 1
DPR_CTRL_RD_START = 1 << 2
DPR_CTRL_FW_EN = 1 << 16

# REG_ICAP_DPR_STATUS bitfields
DPR_ST_TX_FULL = 1 << 0
DPR_ST_RX_EMPTY = 1 << 1
DPR_ST_BUSY = 1 << 2
DPR_ST_FW_BLOCKED = 1 << 3
DPR_ST_PRESENT = 1 << 4
DPR_ST_MB_BUSY = 1 << 5

# REG_SOCK_CTRL / REG_SOCK_STATUS bitfields
SOCK_CTRL_SOFT_RST = 1 << 0
SOCK_CTRL_CLR_STICKY = 1 << 1
SOCK_CTRL_PR_DECOUPLE = 1 << 4
SOCK_ST_COMP_CLK_ALIVE = 1 << 0
SOCK_ST_PR_DECOUPLED = 1 << 11

# MVE Kernel Registers
S_ACC = 0x828
S_STEP = 0x82C
EXPECT_IDCODE = 0x03751093
EXPECT_VENDOR = 0x4F50454E
KID_MVE_A = 0xD0A00001
KID_MVE_B = 0xD0B00002
STEP_MVE_A = 1
STEP_MVE_B = 7
THERMAL_LIMIT_C = 70.0


def read_ecc(tr: Any) -> dict[str, int]:
    return {
        "c0_sec": int(tr.read32(REG_C0_SEC_CNT)),
        "c1_sec": int(tr.read32(REG_C1_SEC_CNT)),
        "c0_ded": int(tr.read32(REG_C0_DED_CNT)),
        "c1_ded": int(tr.read32(REG_C1_DED_CNT)),
    }


def assert_ecc_zero(tr: Any, label: str) -> dict[str, int]:
    ecc = read_ecc(tr)
    if any(v != 0 for v in ecc.values()):
        raise RuntimeError(f"ECC non-zero at {label}: {ecc}")
    return ecc


def icap_tx_count(st: int) -> int:
    return (st >> 8) & 0x1FF


def icap_rx_count(st: int) -> int:
    return (st >> 17) & 0x7F


def icap_clear_fifos(tr: Any, *, fw_en: bool = True, clear_rx: bool = True) -> None:
    val = DPR_CTRL_TX_CLR | (DPR_CTRL_RX_CLR if clear_rx else 0) | (DPR_CTRL_FW_EN if fw_en else 0)
    tr.write32(REG_ICAP_DPR_CTRL, val)
    time.sleep(0.001)
    deadline = time.monotonic() + 0.5
    while time.monotonic() < deadline:
        st = tr.read32(REG_ICAP_DPR_STATUS)
        if icap_tx_count(st) == 0 and ((not clear_rx) or (st & DPR_ST_RX_EMPTY)):
            return
    raise RuntimeError(f"ICAP FIFO clear timed out, status=0x{tr.read32(REG_ICAP_DPR_STATUS):08X}")


def icap_write_words(tr: Any, words: list[int], *, timeout_s: float = 5.0) -> float:
    t0 = time.perf_counter()
    for i, w in enumerate(words):
        if (i & 0x3F) == 0:
            deadline = time.monotonic() + timeout_s
            while True:
                st = tr.read32(REG_ICAP_DPR_STATUS)
                if st & DPR_ST_FW_BLOCKED:
                    raise RuntimeError(f"ICAP firewall blocked at word {i}/0x{w:08X} (status=0x{st:08X})")
                if icap_tx_count(st) < 180 and not (st & DPR_ST_TX_FULL):
                    break
                if time.monotonic() >= deadline:
                    raise RuntimeError(f"ICAP TX FIFO backpressure timeout at word {i} (status=0x{st:08X})")
        tr.write32(REG_ICAP_DATA, w & 0xFFFFFFFF)
    return time.perf_counter() - t0


def icap_wait_idle(tr: Any, *, timeout_s: float = 2.0) -> int:
    """Wait for TX FIFO to drain (or firewall block); note icap_dpr_ctrl stays in ST_WR_STREAM
    with dpr_busy=1 until tx_clr or rd_start is pulsed, so after tx_count==0 wait briefly
    for the 19.53 MHz icap_clk pipeline to clock the final word into ICAPE2."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        st = tr.read32(REG_ICAP_DPR_STATUS)
        if st & DPR_ST_FW_BLOCKED:
            return st
        if icap_tx_count(st) == 0:
            time.sleep(0.002)
            return tr.read32(REG_ICAP_DPR_STATUS)
        time.sleep(0.0005)
    raise RuntimeError(f"ICAP wait_idle timeout, status=0x{tr.read32(REG_ICAP_DPR_STATUS):08X}")


def icap_read_reg(tr: Any, reg_name: str, count: int = 1) -> tuple[list[int], int]:
    icap_clear_fifos(tr, fw_en=True, clear_rx=True)
    pkt = gpb.build_readback_packet(reg_name)
    icap_write_words(tr, pkt)
    st = icap_wait_idle(tr)
    if st & DPR_ST_FW_BLOCKED:
        raise RuntimeError(f"Readback packet '{reg_name}' blocked by firewall: status=0x{st:08X}")
    tr.write32(REG_ICAP_DPR_CTRL, DPR_CTRL_FW_EN | DPR_CTRL_RD_START | ((count & 0xFF) << 8))
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        st = tr.read32(REG_ICAP_DPR_STATUS)
        if icap_rx_count(st) >= count and not (st & DPR_ST_BUSY):
            break
        time.sleep(0.0005)
    else:
        raise RuntimeError(f"Readback '{reg_name}' RX timeout, status=0x{tr.read32(REG_ICAP_DPR_STATUS):08X}")
    vals = []
    for _ in range(count):
        vals.append(int(tr.read32(REG_ICAP_DATA)))
    last_rd = int(tr.read32(REG_ICAP_DPR_LAST_RD))
    return vals, last_rd


def load_partial_words(path: Path) -> tuple[list[int], int, str]:
    raw = read_bytes_buffered(path)
    if len(raw) % 4 != 0:
        raise ValueError(f"Partial bitstream {path} length {len(raw)} is not 4-byte aligned")
    end_crc, checks = compute_xilinx_7s_crc(raw)
    if not checks:
        raise ValueError(f"No CRC checks found in {path}")
    for idx, got, exp in checks:
        if got != exp:
            raise ValueError(f"CRC mismatch in {path} check#{idx}: got=0x{got:08X} exp=0x{exp:08X}")
    words = list(struct.unpack(f">{len(raw) // 4}I", raw))
    return words, end_crc, hashlib.sha256(raw).hexdigest()


def verify_track2_dcmd_and_dma(tr: Any, *, dma_bytes: int = 4 * 1024 * 1024) -> dict[str, Any]:
    res: dict[str, Any] = {}
    dcmd_before = int(tr.read32(REG_PCIE_DCMD)) & 0xFFFF
    res["dcmd_before"] = f"0x{dcmd_before:04X}"
    res["dcmd_restore_portal"] = f"0x{tr.read32(REG_PCIE_DCMD_RESTORE):08X}"

    # If DCMD is currently 0x2810 (MPS=128B), first prove !u_mps_256_q clamp handles C2H/H2C DMA cleanly!
    if ((dcmd_before >> 5) & 0x7) == 0:
        small_n = 64 * 1024
        pat_s = np.random.default_rng(0x2810).integers(0, 256, size=small_n, dtype=np.uint8).tobytes()
        clear_ecc_counters(tr)
        tr.write_dma_buffer(pat_s, 0)
        dma_h2c_ch(tr, 0, 0, 0x0020_0000 // 64, small_n, 128, "t2_128b_h2c")
        tr.write_dma_buffer(bytes(small_n), 0)
        dma_c2h_ch(tr, 0, 0, 0x0020_0000 // 64, small_n, "t2_128b_c2h")
        rb = tr.read_dma_buffer(small_n, 0)
        if rb != pat_s:
            raise RuntimeError("Track 2 MPS=128B safe fallback DMA mismatch!")
        assert_ecc_zero(tr, "t2_128b_fallback")
        res["mps128_fallback_ok"] = True
        # Restore to 0x2030 (MPS=256B)
        restore_res = restore_ep_dcmd_if_supported(tr, 0x2030)
        res["restore_result"] = restore_res
    else:
        res["mps128_fallback_ok"] = "skipped_already_mps256"

    dcmd_after = int(tr.read32(REG_PCIE_DCMD)) & 0xFFFF
    res["dcmd_after"] = f"0x{dcmd_after:04X}"
    if ((dcmd_after >> 5) & 0x7) != 1:
        raise RuntimeError(f"Expected MPS=256B (bits[7:5]==1) after restore, got DCMD=0x{dcmd_after:04X}")

    # Full 4 MiB H2C + C2H regression at 256B MPS (split across CH0/CH1)
    half = dma_bytes // 2
    rng = np.random.default_rng(0x2030)
    clear_ecc_counters(tr)
    for ch in (0, 1):
        pat = rng.integers(0, 256, size=half, dtype=np.uint8).tobytes()
        tr.write_dma_buffer(pat, 0)
        dma_h2c_ch(tr, ch, 0, 0x0040_0000 // 64, half, 256, f"t2_4m_ch{ch}_h2c")
        tr.write_dma_buffer(bytes(half), 0)
        dma_c2h_ch(tr, ch, 0, 0x0040_0000 // 64, half, f"t2_4m_ch{ch}_c2h")
        got = tr.read_dma_buffer(half, 0)
        if got != pat:
            raise RuntimeError(f"Track 2 4 MiB DMA mismatch on CH{ch}")
    res["ecc"] = assert_ecc_zero(tr, "t2_4m_dma")
    res["dma_bytes_verified"] = dma_bytes
    return res


def verify_track3_gate1_icap_firewall(tr: Any) -> dict[str, Any]:
    st0 = int(tr.read32(REG_ICAP_DPR_STATUS))
    win = int(tr.read32(REG_ICAP_DPR_WIN))
    if not (st0 & DPR_ST_PRESENT):
        raise RuntimeError(f"ICAP DPR controller not present! status=0x{st0:08X}")
    win_half = (win >> 25) & 1
    win_row = (win >> 20) & 0x1F
    win_cmin = (win >> 10) & 0x3FF
    win_cmax = win & 0x3FF

    id_vals, id_last = icap_read_reg(tr, "idcode", count=6)
    stat_vals, stat_last = icap_read_reg(tr, "stat", count=6)
    id_real = [v for v in id_vals if v not in (0xFFFFFFDB, 0x00000000, 0xFFFFFFFF)]
    stat_real = [v for v in stat_vals if v not in (0xFFFFFFDB, 0x00000000, 0xFFFFFFFF)]
    if not id_real or not stat_real:
        raise RuntimeError(f"ICAPE2 empty readback: id_vals={[hex(v) for v in id_vals]} stat_vals={[hex(v) for v in stat_vals]}")
    idcode = id_real[0]
    stat = stat_real[0]
    # UG470 IDCODE[31:28] is silicon revision nibble; [27:0] must match EXPECT_IDCODE
    if (idcode & 0x0FFFFFFF) != EXPECT_IDCODE:
        raise RuntimeError(f"ICAPE2 IDCODE mismatch: got=0x{idcode:08X} raw={[hex(v) for v in id_vals]} exp_base=0x{EXPECT_IDCODE:08X}")

    # Firewall negative test 1: out-of-window FAR (col = win_cmin - 1)
    bad_far_words = [
        0xFFFFFFFF, 0xAA995566, 0x20000000,
        gpb.type1_hdr(gpb.OP_WR, gpb.REG_FAR, 1),
        gpb.make_far(0, win_half, win_row, win_cmin - 1, 0),
        0x20000000,
    ]
    icap_clear_fifos(tr, fw_en=True, clear_rx=True)
    for w in bad_far_words:
        tr.write32(REG_ICAP_DATA, w)
    st_bad_far = icap_wait_idle(tr)
    if not (st_bad_far & DPR_ST_FW_BLOCKED):
        time.sleep(0.01)
        st_bad_far = tr.read32(REG_ICAP_DPR_STATUS)
    if not (st_bad_far & DPR_ST_FW_BLOCKED):
        raise RuntimeError(f"Firewall FAILED to block out-of-window FAR col={win_cmin-1}! st=0x{st_bad_far:08X}")

    # Firewall negative test 2: forbidden CMD_IPROG
    bad_cmd_words = [
        0xFFFFFFFF, 0xAA995566, 0x20000000,
        gpb.type1_hdr(gpb.OP_WR, gpb.REG_CMD, 1),
        gpb.CMD_IPROG,
        0x20000000,
    ]
    icap_clear_fifos(tr, fw_en=True, clear_rx=True)
    for w in bad_cmd_words:
        tr.write32(REG_ICAP_DATA, w)
    st_bad_cmd = icap_wait_idle(tr)
    if not (st_bad_cmd & DPR_ST_FW_BLOCKED):
        time.sleep(0.01)
        st_bad_cmd = tr.read32(REG_ICAP_DPR_STATUS)
    if not (st_bad_cmd & DPR_ST_FW_BLOCKED):
        raise RuntimeError(f"Firewall FAILED to block CMD_IPROG! st=0x{st_bad_cmd:08X}")

    # Clear firewall sticky and verify board is still alive
    icap_clear_fifos(tr, fw_en=True, clear_rx=True)
    if int(tr.read32(S_MAGIC)) != EXPECTED_SOCK_MAGIC:
        raise RuntimeError("Socket magic corrupted after firewall negative test!")

    return {
        "dpr_win_raw": f"0x{win:08X}",
        "win_half": win_half,
        "win_row": win_row,
        "win_col_min": win_cmin,
        "win_col_max": win_cmax,
        "idcode": f"0x{idcode:08X}",
        "idcode_rev": (idcode >> 28) & 0xF,
        "idcode_raw": [f"0x{v:08X}" for v in id_vals],
        "stat": f"0x{stat:08X}",
        "stat_raw": [f"0x{v:08X}" for v in stat_vals],
        "fw_blocked_out_of_win_far": True,
        "fw_blocked_iprog": True,
    }


def check_mve_kernel(tr: Any, exp_kid: int, exp_step: int, label: str) -> dict[str, Any]:
    magic = int(tr.read32(S_MAGIC))
    vendor = int(tr.read32(S_VENDOR_ID))
    kid = int(tr.read32(S_KERNEL_ID))
    step = int(tr.read32(S_STEP))
    if magic != EXPECTED_SOCK_MAGIC or vendor != EXPECT_VENDOR or kid != exp_kid or step != exp_step:
        raise RuntimeError(
            f"[{label}] Kernel header mismatch: magic=0x{magic:08X} vendor=0x{vendor:08X} "
            f"kid=0x{kid:08X} (exp 0x{exp_kid:08X}) step={step} (exp {exp_step})"
        )
    # Reset accumulator & trigger 5 steps
    tr.write32(S_CTRL, 0x6)  # clr done + clr acc
    acc0 = int(tr.read32(S_ACC))
    for _ in range(5):
        tr.write32(S_CTRL, 0x1)
    acc1 = int(tr.read32(S_ACC))
    if acc0 != 0 or acc1 != 5 * exp_step:
        raise RuntimeError(f"[{label}] Accumulator check failed: acc0={acc0} acc1={acc1} exp={5*exp_step}")
    pat = (exp_kid ^ 0xA5A55A5A) & 0xFFFFFFFF
    tr.write32(S_SCRATCH, pat)
    got_pat = int(tr.read32(S_SCRATCH))
    if got_pat != pat:
        raise RuntimeError(f"[{label}] Scratch mismatch: got=0x{got_pat:08X} exp=0x{pat:08X}")
    return {"kid": f"0x{kid:08X}", "step": step, "acc_5_steps": acc1}


def set_pr_decouple(tr: Any, enable: bool, timeout_s: float = 0.5) -> None:
    cur = int(tr.read32(REG_SOCK_CTRL)) & ~SOCK_CTRL_CLR_STICKY
    nxt = (cur | SOCK_CTRL_PR_DECOUPLE) if enable else (cur & ~SOCK_CTRL_PR_DECOUPLE)
    tr.write32(REG_SOCK_CTRL, nxt)
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        st = int(tr.read32(REG_SOCK_STATUS))
        if bool(st & SOCK_ST_PR_DECOUPLED) == enable:
            return
        time.sleep(0.0005)
    raise RuntimeError(f"Timeout waiting for pr_decoupled={enable}, sock_status=0x{tr.read32(REG_SOCK_STATUS):08X}")


def pulse_kernel_soft_reset(tr: Any) -> None:
    cur = int(tr.read32(REG_SOCK_CTRL)) & ~(SOCK_CTRL_CLR_STICKY | SOCK_CTRL_PR_DECOUPLE)
    tr.write32(REG_SOCK_CTRL, cur | SOCK_CTRL_SOFT_RST)
    time.sleep(0.001)
    tr.write32(REG_SOCK_CTRL, (cur & ~SOCK_CTRL_SOFT_RST) | SOCK_CTRL_CLR_STICKY)
    time.sleep(0.001)
    tr.write32(REG_SOCK_CTRL, cur & ~SOCK_CTRL_SOFT_RST)


def verify_track3_live_swaps(
    tr: Any,
    partial_a: Path,
    partial_b: Path,
    *,
    swaps: int = 10,
    ddr_bytes: int = 1024 * 1024,
) -> dict[str, Any]:
    words_a, crc_a, sha_a = load_partial_words(partial_a)
    words_b, crc_b, sha_b = load_partial_words(partial_b)

    # Pre-fill 1 MiB CH0 + 1 MiB CH1 persistence buffers
    rng = np.random.default_rng(0xD0A0B002)
    pat_c0 = rng.integers(0, 256, size=ddr_bytes, dtype=np.uint8).tobytes()
    pat_c1 = rng.integers(0, 256, size=ddr_bytes, dtype=np.uint8).tobytes()
    ddr_base = 0x0010_0000
    clear_ecc_counters(tr)
    tr.write_dma_buffer(pat_c0, 0)
    dma_h2c_ch(tr, 0, 0, ddr_base // 64, ddr_bytes, 256, "dpr_prefill_c0")
    tr.write_dma_buffer(pat_c1, 0)
    dma_h2c_ch(tr, 1, 0, ddr_base // 64, ddr_bytes, 256, "dpr_prefill_c1")
    assert_ecc_zero(tr, "dpr_prefill")

    # Verify initial resident Kernel A
    init_res = check_mve_kernel(tr, KID_MVE_A, STEP_MVE_A, "initial_A")

    swap_log = []
    for i in range(swaps):
        temp_c = guard_temp(tr, THERMAL_LIMIT_C)
        to_b = (i % 2 == 0)
        tag = "B" if to_b else "A"
        words = words_b if to_b else words_a
        exp_kid = KID_MVE_B if to_b else KID_MVE_A
        exp_step = STEP_MVE_B if to_b else STEP_MVE_A

        set_pr_decouple(tr, True)
        icap_clear_fifos(tr, fw_en=True, clear_rx=True)
        stream_s = icap_write_words(tr, words)
        st = icap_wait_idle(tr)
        if st & DPR_ST_FW_BLOCKED:
            raise RuntimeError(f"Swap {i+1}->{tag} blocked by firewall! status=0x{st:08X}")
        icap_clear_fifos(tr, fw_en=True, clear_rx=False)
        set_pr_decouple(tr, False)
        pulse_kernel_soft_reset(tr)
        kres = check_mve_kernel(tr, exp_kid, exp_step, f"swap_{i+1}_{tag}")

        ddr_checked = False
        if i in (0, swaps // 2 - 1, swaps - 1):
            tr.write_dma_buffer(bytes(ddr_bytes), 0)
            dma_c2h_ch(tr, 0, 0, ddr_base // 64, ddr_bytes, f"dpr_check_c0_s{i+1}")
            if tr.read_dma_buffer(ddr_bytes, 0) != pat_c0:
                raise RuntimeError(f"CH0 DDR3 persistence FAILED after swap {i+1}->{tag}!")
            tr.write_dma_buffer(bytes(ddr_bytes), 0)
            dma_c2h_ch(tr, 1, 0, ddr_base // 64, ddr_bytes, f"dpr_check_c1_s{i+1}")
            if tr.read_dma_buffer(ddr_bytes, 0) != pat_c1:
                raise RuntimeError(f"CH1 DDR3 persistence FAILED after swap {i+1}->{tag}!")
            assert_ecc_zero(tr, f"swap_{i+1}_{tag}")
            ddr_checked = True

        swap_log.append({
            "swap": i + 1,
            "target": tag,
            "words": len(words),
            "stream_ms": round(stream_s * 1000.0, 2),
            "temp_c": round(temp_c, 2),
            "ddr_verified": ddr_checked,
            **kres,
        })

    return {
        "partial_a": {"path": str(partial_a), "words": len(words_a), "crc32c": f"0x{crc_a:08X}", "sha256": sha_a},
        "partial_b": {"path": str(partial_b), "words": len(words_b), "crc32c": f"0x{crc_b:08X}", "sha256": sha_b},
        "initial_kernel": init_res,
        "swaps_passed": len(swap_log),
        "ddr_bytes_per_channel": ddr_bytes,
        "ecc_final": assert_ecc_zero(tr, "dpr_final"),
        "swap_log": swap_log,
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Live HIL verification for Track 2 + Track 3 DPR MVE")
    ap.add_argument("--device", default=DEFAULT_WIN32_DEVICE_PATH, help="Win32 device path or Linux PCI BDF")
    ap.add_argument("--backend", choices=("auto", "win32", "vfio", "sysfs"), default="auto", help="PCIe transport backend")
    ap.add_argument("--partial-a", type=Path, required=True)
    ap.add_argument("--partial-b", type=Path, required=True)
    ap.add_argument("--swaps", type=int, default=10)
    ap.add_argument("--dma-bytes", type=int, default=4 * 1024 * 1024)
    ap.add_argument("--out-json", type=Path, default=None)
    args = ap.parse_args(argv)

    with create_pcie_transport(args.device, backend=args.backend) as tr:
        t0 = guard_temp(tr, THERMAL_LIMIT_C)
        report: dict[str, Any] = {
            "device": args.device,
            "backend": args.backend,
            "magic": f"0x{tr.read32(REG_MAGIC):08X}",
            "ddr3_status": f"0x{tr.read32(REG_DDR3_STATUS):08X}",
            "temp_start_c": round(t0, 2),
        }
        report["track2"] = verify_track2_dcmd_and_dma(tr, dma_bytes=args.dma_bytes)
        report["track3_gate1"] = verify_track3_gate1_icap_firewall(tr)
        report["track3_swaps"] = verify_track3_live_swaps(
            tr, args.partial_a, args.partial_b, swaps=args.swaps
        )
        report["temp_end_c"] = round(read_lm73_c(tr), 2)
        report["status"] = "ALL_PASS"
        out_txt = json.dumps(report, indent=2) + "\n"
        if args.out_json:
            write_text_buffered(args.out_json, out_txt)
        print(out_txt)
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
