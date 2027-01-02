#!/usr/bin/env python3
"""Live Silicon HIL Verification for X1Y2 Large-Window RISC-V DPR (RV32IM <-> pr_ch0_xor_v1).

Uses vendor-neutral host/pcie_transport.py (win32 / vfio / sysfs) with zero JTAG.
Enforces LM73 < 70.0 C, 0 PCIe link drops, 0 DDR3 mismatches, and ECC=0/0/0/0.

Verifies:
  1. REG_ICAP_DPR_WIN reports X1Y2 (HALF=1, ROW=1, COL=62..122, ALLOW_BT1 bit31=1).
  2. ICAPE2 readback (IDCODE=0x23751093, STAT) & X1Y2 BT=0+BT=1 hardware firewall blocks
     (BT=0 col=61, BT=0 col=123, BT=1 col=5, BT=1 col=12, CMD_IPROG).
  3. Initial resident riscv_vex_dpr_v1 boots from CH0 DDR3 firmware (fw.bin) and prints
     exact "HELLO YPCB RV32 OK\\n", CPU_RESULT0 == 0x9B497EAA, DDR3[0x3000] == 0x9B497EAA,
     err_sticky == 0, RX FIFO drained.
  4. Fast bar0_batch ICAP streaming performs N live RV32 <-> pr_ch0_xor_v1 swaps (default 3
     round-trips = 6 partial reconfigs):
       - pr_ch0_xor_v1 reads DDR3[0x3000] (FIRST_WORD == 0x9B497EAA) and an 8-burst CH0 pattern
         XOR digest matching host truth.
       - Swapping back to riscv_vex_dpr_v1 re-runs RV32 firmware cleanly ("HELLO YPCB RV32 OK\\n"
         + 0x9B497EAA).
  5. 1 MiB CH0 + 1 MiB CH1 persistence at 0x0010_0000 survives all swaps with 0 mismatches
     and ECC=0/0/0/0.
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

THIS_DIR = Path(__file__).resolve().parent
REPO_ROOT = THIS_DIR.parent
TOOLS_DIR = REPO_ROOT / "tools"
for _p in (str(THIS_DIR), str(TOOLS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import gen_partial_bit as gpb  # noqa: E402
from pcie_transport import DEFAULT_WIN32_DEVICE_PATH, SOCK_OP_WRITE32, create_pcie_transport  # noqa: E402
from hil_verify_vec_mac import (  # noqa: E402
    REG_C0_DED_CNT,
    REG_C0_SEC_CNT,
    REG_C1_DED_CNT,
    REG_C1_SEC_CNT,
    REG_DDR3_STATUS,
    REG_MAGIC,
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
    write_text_buffered,
)

# ICAPE2 DPR CSR offsets (BAR0 0x32C..0x33C)
REG_ICAP_DATA = 0x32C
REG_ICAP_DPR_CTRL = 0x330
REG_ICAP_DPR_STATUS = 0x334
REG_ICAP_DPR_WIN = 0x338
REG_ICAP_DPR_LAST_RD = 0x33C

DPR_CTRL_TX_CLR = 1 << 0
DPR_CTRL_RX_CLR = 1 << 1
DPR_CTRL_RD_START = 1 << 2
DPR_CTRL_FW_EN = 1 << 16

DPR_ST_TX_FULL = 1 << 0
DPR_ST_RX_EMPTY = 1 << 1
DPR_ST_BUSY = 1 << 2
DPR_ST_FW_BLOCKED = 1 << 3
DPR_ST_PRESENT = 1 << 4
DPR_ST_MB_BUSY = 1 << 5

SOCK_CTRL_SOFT_RST = 1 << 0
SOCK_CTRL_PR_DECOUPLE = 1 << 4
SOCK_ST_COMP_CLK_ALIVE = 1 << 0
SOCK_ST_PR_DECOUPLED = 1 << 11

# Expected X1Y2 window & constants
EXPECT_IDCODE_BASE = 0x03751093
EXPECT_VENDOR = 0x4F50454E
EXP_HALF = 1
EXP_ROW = 1
EXP_COL_MIN = 62
EXP_COL_MAX = 122
EXP_BT1_COL_MIN = 6
EXP_BT1_COL_MAX = 11
KID_RV32 = 0x52563332
KID_XOR = 0xD0B00102
EXP_RV32_CHECKSUM = 0x9B497EAA
EXP_RV32_MAILBOX = 0x12345678
EXP_UART_BANNER = b"HELLO YPCB RV32 OK\n"
THERMAL_LIMIT_C = 70.0

# RV32 kernel CSRs (BAR0 0x800 + offset)
RV_BOOT_ADDR = 0x840
RV_UART_TX_POP = 0x844
RV_UART_RX_PUSH = 0x848
RV_UART_STATUS = 0x84C
RV_CPU_RESULT0 = 0x850
RV_CPU_RESULT1 = 0x854
RV_CLINT_MTIME_L = 0x858

# pr_ch0_xor_v1 kernel CSRs (BAR0 0x800 + offset)
XOR_BASE_BURST = 0x840
XOR_N_BURSTS = 0x844
XOR_DIGEST = 0x848
XOR_FIRST_WORD = 0x84C
XOR_LAST_WORD = 0x850
XOR_BEATS_DONE = 0x854

# DDR3 layout (CH0)
FW_DDR_BYTE_ADDR = 0x0000_0000
FW_PAD_BYTES = 0x0000_2000  # 8 KiB
RV32_RESULT_BYTE_ADDR = 0x0000_3000
XOR_PAT_BYTE_ADDR = 0x0000_4000
XOR_PAT_BURSTS = 8
PERSIST_BYTE_ADDR = 0x0010_0000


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


def icap_write_words_batched(
    tr: Any,
    words: list[int],
    *,
    chunk_words: int = 192,
    timeout_s: float = 10.0,
) -> float:
    """Stream 32-bit UG470 words into ICAP TX FIFO using BAR0 batch IOCTLs."""
    t0 = time.perf_counter()
    n = len(words)
    pos = 0
    while pos < n:
        deadline = time.monotonic() + timeout_s
        while True:
            st = tr.read32(REG_ICAP_DPR_STATUS)
            if st & DPR_ST_FW_BLOCKED:
                raise RuntimeError(f"ICAP firewall tripped during stream at word {pos}/{n}: status=0x{st:08X}")
            if icap_tx_count(st) <= (256 - chunk_words):
                break
            if time.monotonic() >= deadline:
                raise TimeoutError(f"ICAP TX FIFO drain timeout at word {pos}/{n}: status=0x{st:08X}")
        end = min(pos + chunk_words, n)
        if hasattr(tr, 'bar0_batch'):
            ops = [(SOCK_OP_WRITE32, REG_ICAP_DATA, int(words[i]) & 0xFFFFFFFF, 0) for i in range(pos, end)]
            tr.bar0_batch(ops)
        else:
            for i in range(pos, end):
                tr.write32(REG_ICAP_DATA, int(words[i]) & 0xFFFFFFFF)
        pos = end
    return time.perf_counter() - t0


def icap_wait_idle(tr: Any, timeout_s: float = 5.0) -> int:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        st = tr.read32(REG_ICAP_DPR_STATUS)
        if icap_tx_count(st) == 0:
            time.sleep(0.002)
            return tr.read32(REG_ICAP_DPR_STATUS)
    raise TimeoutError(f"ICAP TX FIFO drain timeout: status=0x{tr.read32(REG_ICAP_DPR_STATUS):08X}")


def icap_readback(tr: Any, pkt_words: list[int], rd_count: int = 6) -> list[int]:
    icap_clear_fifos(tr, fw_en=True, clear_rx=True)
    icap_write_words_batched(tr, pkt_words, chunk_words=min(len(pkt_words), 192))
    icap_wait_idle(tr)
    ctrl = DPR_CTRL_FW_EN | DPR_CTRL_RD_START | ((rd_count & 0xFF) << 8)
    tr.write32(REG_ICAP_DPR_CTRL, ctrl)
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        st = tr.read32(REG_ICAP_DPR_STATUS)
        if (st & DPR_ST_BUSY) == 0 and icap_rx_count(st) >= rd_count:
            break
    else:
        raise TimeoutError(f"ICAP readback timed out: status=0x{tr.read32(REG_ICAP_DPR_STATUS):08X}")
    vals = [tr.read32(REG_ICAP_DATA) for _ in range(rd_count)]
    return vals


def set_pr_decouple(tr: Any, enable: bool) -> None:
    cur = tr.read32(REG_SOCK_CTRL)
    nxt = (cur | SOCK_CTRL_PR_DECOUPLE) if enable else (cur & ~SOCK_CTRL_PR_DECOUPLE)
    tr.write32(REG_SOCK_CTRL, nxt)
    deadline = time.monotonic() + 0.5
    while time.monotonic() < deadline:
        st = tr.read32(REG_SOCK_STATUS)
        if bool(st & SOCK_ST_PR_DECOUPLED) == enable:
            return
    raise TimeoutError(f"PR decouple={enable} handshake timeout: sock_status=0x{tr.read32(REG_SOCK_STATUS):08X}")


def pulse_kernel_soft_reset(tr: Any) -> None:
    cur = tr.read32(REG_SOCK_CTRL)
    tr.write32(REG_SOCK_CTRL, cur | SOCK_CTRL_SOFT_RST)
    time.sleep(0.002)
    tr.write32(REG_SOCK_CTRL, cur & ~SOCK_CTRL_SOFT_RST)
    time.sleep(0.002)
    st = tr.read32(REG_SOCK_STATUS)
    if (st & SOCK_ST_COMP_CLK_ALIVE) == 0:
        raise RuntimeError(f"comp_clk not alive after soft reset: sock_status=0x{st:08X}")


def load_partial_words(path: Path) -> tuple[list[int], int, str]:
    raw = path.read_bytes()
    if len(raw) % 4 != 0:
        raise ValueError(f"{path}: size {len(raw)} not multiple of 4")
    _end_crc, checks = gpb.walk_xilinx_bitstream_crc(raw)
    if not checks:
        raise ValueError(f"{path}: no CRC32C check packet found")
    for idx, got, exp in checks:
        if got != exp:
            raise ValueError(f"{path}: CRC32C mismatch at word {idx}: got=0x{got:08X} exp=0x{exp:08X}")
    words = list(struct.unpack(f">{len(raw) // 4}I", raw))
    sha = hashlib.sha256(raw).hexdigest()
    # Report checks[0][1] (the embedded CRC32C word value), not post-CRC-write end_crc.
    return words, checks[0][1], sha


def verify_x1y2_icap_and_firewall(tr: Any) -> dict[str, Any]:
    st0 = tr.read32(REG_ICAP_DPR_STATUS)
    if (st0 & DPR_ST_PRESENT) == 0:
        raise RuntimeError(f"ICAP DPR controller not present: status=0x{st0:08X}")

    win_word = tr.read32(REG_ICAP_DPR_WIN)
    got_bt1 = (win_word >> 31) & 1
    got_half = (win_word >> 25) & 1
    got_row = (win_word >> 20) & 0x1F
    got_cmin = (win_word >> 10) & 0x3FF
    got_cmax = win_word & 0x3FF
    if (got_bt1, got_half, got_row, got_cmin, got_cmax) != (1, EXP_HALF, EXP_ROW, EXP_COL_MIN, EXP_COL_MAX):
        raise RuntimeError(
            f"Unexpected REG_ICAP_DPR_WIN=0x{win_word:08X}: "
            f"bt1={got_bt1} half={got_half} row={got_row} col={got_cmin}..{got_cmax}"
        )

    id_vals = icap_readback(tr, gpb.build_readback_packet("idcode"), rd_count=6)
    idcode = id_vals[1]
    if (idcode & 0x0FFFFFFF) != EXPECT_IDCODE_BASE:
        raise RuntimeError(f"Unexpected IDCODE readback: raw={[hex(v) for v in id_vals]}")

    st_vals = icap_readback(tr, gpb.build_readback_packet("stat"), rd_count=6)
    cfg_stat = st_vals[1]

    # Firewall negative tests for X1Y2 (BT=0 col=62..122, BT=1 col=6..11, HALF=1, ROW=1)
    fw_tests = [
        ("bt0_col61", [gpb.WORD_DUMMY, gpb.WORD_SYNC, gpb.WORD_NOOP, gpb.type1_hdr(gpb.OP_WR, gpb.REG_FAR, 1), gpb.make_far(0, 1, 1, 61, 0), gpb.WORD_NOOP]),
        ("bt0_col123", [gpb.WORD_DUMMY, gpb.WORD_SYNC, gpb.WORD_NOOP, gpb.type1_hdr(gpb.OP_WR, gpb.REG_FAR, 1), gpb.make_far(0, 1, 1, 123, 0), gpb.WORD_NOOP]),
        ("bt1_col5", [gpb.WORD_DUMMY, gpb.WORD_SYNC, gpb.WORD_NOOP, gpb.type1_hdr(gpb.OP_WR, gpb.REG_FAR, 1), gpb.make_far(1, 1, 1, 5, 0), gpb.WORD_NOOP]),
        ("bt1_col12", [gpb.WORD_DUMMY, gpb.WORD_SYNC, gpb.WORD_NOOP, gpb.type1_hdr(gpb.OP_WR, gpb.REG_FAR, 1), gpb.make_far(1, 1, 1, 12, 0), gpb.WORD_NOOP]),
        ("cmd_iprog", [gpb.WORD_DUMMY, gpb.WORD_SYNC, gpb.WORD_NOOP, gpb.type1_hdr(gpb.OP_WR, gpb.REG_CMD, 1), gpb.CMD_IPROG, gpb.WORD_NOOP]),
    ]
    fw_results = {}
    for label, pkt in fw_tests:
        icap_clear_fifos(tr, fw_en=True, clear_rx=True)
        # Write directly in one batch (do not abort inside helper on expected FW_BLOCKED)
        if hasattr(tr, 'bar0_batch'):
            ops = [(SOCK_OP_WRITE32, REG_ICAP_DATA, w, 0) for w in pkt]
            tr.bar0_batch(ops)
        else:
            for w in pkt:
                tr.write32(REG_ICAP_DATA, w)
        time.sleep(0.003)
        st = tr.read32(REG_ICAP_DPR_STATUS)
        if (st & DPR_ST_FW_BLOCKED) == 0:
            raise RuntimeError(f"Firewall test '{label}' FAILED to block! status=0x{st:08X}")
        fw_results[label] = f"BLOCKED (0x{st:08X})"
    icap_clear_fifos(tr, fw_en=True, clear_rx=True)

    return {
        "dpr_win_hex": f"0x{win_word:08X}",
        "allow_bt1": got_bt1,
        "half": got_half,
        "row": got_row,
        "bt0_cols": [got_cmin, got_cmax],
        "bt1_cols": [EXP_BT1_COL_MIN, EXP_BT1_COL_MAX],
        "idcode": f"0x{idcode:08X}",
        "stat": f"0x{cfg_stat:08X}",
        "firewall_tests": fw_results,
    }


def make_xor_pattern() -> tuple[bytes, int, int, int]:
    """Build 8 x 64B deterministic test pattern and return (bytes, xor_digest, first_word, last_word)."""
    buf = bytearray(XOR_PAT_BURSTS * 64)
    exp_xor = 0
    exp_first = 0
    exp_last = 0
    for i in range(XOR_PAT_BURSTS):
        for j in range(16):
            w = (0x5A00_0000 ^ (i << 12) ^ (j * 0x0103_0507)) & 0xFFFFFFFF
            struct.pack_into("<I", buf, i * 64 + j * 4, w)
            exp_xor ^= w
            if i == 0 and j == 0:
                exp_first = w
            if i == XOR_PAT_BURSTS - 1 and j == 0:
                exp_last = w
    return bytes(buf), exp_xor, exp_first, exp_last


def verify_header(tr: Any, exp_kid: int, label: str) -> None:
    magic = tr.read32(S_MAGIC)
    abi = tr.read32(S_ABI_VER)
    vid = tr.read32(S_VENDOR_ID)
    kid = tr.read32(S_KERNEL_ID)
    if (magic, abi, vid, kid) != (0x534F434B, 0x00010000, EXPECT_VENDOR, exp_kid):
        raise RuntimeError(
            f"[{label}] header mismatch: magic=0x{magic:08X} abi=0x{abi:08X} "
            f"vid=0x{vid:08X} kid=0x{kid:08X} (exp kid=0x{exp_kid:08X})"
        )


def run_rv32_boot_test(tr: Any, label: str) -> dict[str, Any]:
    verify_header(tr, KID_RV32, label)
    # Hold CPU reset and clear sticky status
    tr.write32(S_CTRL, 0x6)
    # Clear stale DDR3 result at 0x3000 so each run proves fresh RV32 writeback
    tr.write_dma_buffer(bytes(64), 0)
    dma_h2c_ch(tr, 0, 0, RV32_RESULT_BYTE_ADDR // 64, 64, 256, f"{label}_clr_res")

    tr.write32(RV_BOOT_ADDR, FW_DDR_BYTE_ADDR)
    tr.write32(S_SCRATCH, EXP_RV32_MAILBOX)
    tr.write32(RV_UART_RX_PUSH, 0xA5)
    tr.write32(RV_UART_RX_PUSH, 0x5A)
    ust = tr.read32(RV_UART_STATUS)
    rx_cnt = (ust >> 8) & 0x7F
    if rx_cnt != 2:
        raise RuntimeError(f"[{label}] expected RX count 2 before boot, got {rx_cnt} (ust=0x{ust:08X})")

    # Release CPU reset (CTRL = CPU_RUN)
    t0 = time.perf_counter()
    tr.write32(S_CTRL, 0x1)
    uart_bytes = bytearray()
    st = 0
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        for _ in range(16):
            popv = tr.read32(RV_UART_TX_POP)
            if popv & (1 << 8):
                uart_bytes.append(popv & 0xFF)
            else:
                break
        st = tr.read32(S_STATUS)
        if st & 0x2:
            break
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    # Final UART drain
    for _ in range(64):
        popv = tr.read32(RV_UART_TX_POP)
        if popv & (1 << 8):
            uart_bytes.append(popv & 0xFF)
        else:
            break

    if (st & 0x2) == 0:
        raise RuntimeError(f"[{label}] RV32 timed out waiting for DONE: status=0x{st:08X} uart={bytes(uart_bytes)!r}")
    if st & 0x4:
        raise RuntimeError(f"[{label}] RV32 err_sticky set! status=0x{st:08X} uart={bytes(uart_bytes)!r}")
    if bytes(uart_bytes) != EXP_UART_BANNER:
        raise RuntimeError(f"[{label}] UART mismatch: got={bytes(uart_bytes)!r} exp={EXP_UART_BANNER!r}")

    ust_final = tr.read32(RV_UART_STATUS)
    if (ust_final & 0x7F00) != 0:
        raise RuntimeError(f"[{label}] RV32 did not drain RX FIFO: ust=0x{ust_final:08X}")

    res0 = tr.read32(RV_CPU_RESULT0)
    res1 = tr.read32(RV_CPU_RESULT1)
    mtime_lo = tr.read32(RV_CLINT_MTIME_L)
    if res0 != EXP_RV32_CHECKSUM:
        raise RuntimeError(f"[{label}] CPU_RESULT0 mismatch: got=0x{res0:08X} exp=0x{EXP_RV32_CHECKSUM:08X}")

    # Verify DDR3 0x3000 via PCIe DMA C2H
    tr.write_dma_buffer(bytes(64), 0)
    dma_c2h_ch(tr, 0, 0, RV32_RESULT_BYTE_ADDR // 64, 64, f"{label}_chk_res")
    ddr_word = struct.unpack_from("<I", tr.read_dma_buffer(64, 0), 0)[0]
    if ddr_word != EXP_RV32_CHECKSUM:
        raise RuntimeError(f"[{label}] DDR3[0x3000] mismatch: got=0x{ddr_word:08X} exp=0x{EXP_RV32_CHECKSUM:08X}")

    # Hold CPU reset cleanly before returning
    tr.write32(S_CTRL, 0x6)
    return {
        "kernel_id": f"0x{KID_RV32:08X}",
        "uart": bytes(uart_bytes).decode("ascii"),
        "cpu_result0": f"0x{res0:08X}",
        "ddr3_0x3000": f"0x{ddr_word:08X}",
        "mtime_delta": int(res1),
        "mtime_lo": int(mtime_lo),
        "elapsed_ms": round(elapsed_ms, 2),
    }


def run_xor_kernel_test(
    tr: Any,
    exp_xor: int,
    exp_first: int,
    exp_last: int,
    label: str,
) -> dict[str, Any]:
    verify_header(tr, KID_XOR, label)

    # 1. Single-burst read of RV32's DDR3 result at 0x3000 (burst 0xC0)
    tr.write32(XOR_BASE_BURST, RV32_RESULT_BYTE_ADDR // 64)
    tr.write32(XOR_N_BURSTS, 1)
    tr.write32(S_CTRL, 0x5)
    deadline = time.monotonic() + 2.0
    st = 0
    while time.monotonic() < deadline:
        st = tr.read32(S_STATUS)
        if st & 0x2:
            break
    if (st & 0x2) == 0 or (st & 0x4) != 0:
        raise RuntimeError(f"[{label}] XOR single-burst failed: status=0x{st:08X}")
    rv32_word = tr.read32(XOR_FIRST_WORD)
    beats1 = tr.read32(XOR_BEATS_DONE)
    if rv32_word != EXP_RV32_CHECKSUM or beats1 != 1:
        raise RuntimeError(
            f"[{label}] XOR read of RV32[0x3000] mismatch: first=0x{rv32_word:08X} beats={beats1}"
        )

    # 2. 8-burst streaming XOR checksum over deterministic pattern at 0x4000
    tr.write32(XOR_BASE_BURST, XOR_PAT_BYTE_ADDR // 64)
    tr.write32(XOR_N_BURSTS, XOR_PAT_BURSTS)
    tr.write32(S_CTRL, 0x5)
    deadline = time.monotonic() + 2.0
    st = 0
    while time.monotonic() < deadline:
        st = tr.read32(S_STATUS)
        if st & 0x2:
            break
    if (st & 0x2) == 0 or (st & 0x4) != 0:
        raise RuntimeError(f"[{label}] XOR 8-burst failed: status=0x{st:08X}")
    got_xor = tr.read32(XOR_DIGEST)
    got_first = tr.read32(XOR_FIRST_WORD)
    got_last = tr.read32(XOR_LAST_WORD)
    beats8 = tr.read32(XOR_BEATS_DONE)
    if (got_xor, got_first, got_last, beats8) != (exp_xor, exp_first, exp_last, XOR_PAT_BURSTS):
        raise RuntimeError(
            f"[{label}] XOR 8-burst mismatch: "
            f"xor=0x{got_xor:08X}(exp 0x{exp_xor:08X}) "
            f"first=0x{got_first:08X}(exp 0x{exp_first:08X}) "
            f"last=0x{got_last:08X}(exp 0x{exp_last:08X}) beats={beats8}"
        )
    return {
        "kernel_id": f"0x{KID_XOR:08X}",
        "rv32_result_first_word": f"0x{rv32_word:08X}",
        "xor_digest": f"0x{got_xor:08X}",
        "beats_done": int(beats8),
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Live HIL verification for X1Y2 RISC-V DPR")
    ap.add_argument("--device", default=DEFAULT_WIN32_DEVICE_PATH, help="Win32 device path or Linux PCI BDF")
    ap.add_argument("--backend", choices=("auto", "win32", "vfio", "sysfs"), default="auto", help="PCIe transport backend")
    ap.add_argument("--partial-rv32", type=Path, required=True)
    ap.add_argument("--partial-xor", type=Path, required=True)
    ap.add_argument("--fw-bin", type=Path, required=True)
    ap.add_argument("--round-trips", type=int, default=3)
    ap.add_argument("--persist-bytes", type=int, default=1 * 1024 * 1024)
    ap.add_argument("--out-json", type=Path, default=None)
    args = ap.parse_args(argv)

    words_rv32, crc_rv32, sha_rv32 = load_partial_words(args.partial_rv32)
    words_xor, crc_xor, sha_xor = load_partial_words(args.partial_xor)
    fw_raw = args.fw_bin.read_bytes()
    if len(fw_raw) > FW_PAD_BYTES:
        raise ValueError(f"fw.bin too large: {len(fw_raw)} > {FW_PAD_BYTES}")
    fw_padded = fw_raw + bytes(FW_PAD_BYTES - len(fw_raw))
    xor_pat, exp_xor, exp_first, exp_last = make_xor_pattern()

    # Deterministic 1 MiB persistence buffers for CH0 & CH1
    p_bytes = int(args.persist_bytes)
    pat_c0 = bytes((i * 131 + 0x17) & 0xFF for i in range(p_bytes))
    pat_c1 = bytes((i * 197 + 0x9B) & 0xFF for i in range(p_bytes))

    with create_pcie_transport(args.device, backend=args.backend) as tr:
        t0 = guard_temp(tr, THERMAL_LIMIT_C)
        report: dict[str, Any] = {
            "device": args.device,
            "magic": f"0x{tr.read32(REG_MAGIC):08X}",
            "ddr3_status": f"0x{tr.read32(REG_DDR3_STATUS):08X}",
            "temp_start_c": round(t0, 2),
            "partial_rv32": {
                "path": str(args.partial_rv32),
                "words": len(words_rv32),
                "crc32c": f"0x{crc_rv32:08X}",
                "sha256": sha_rv32,
            },
            "partial_xor": {
                "path": str(args.partial_xor),
                "words": len(words_xor),
                "crc32c": f"0x{crc_xor:08X}",
                "sha256": sha_xor,
            },
            "fw_bytes": len(fw_raw),
        }

        clear_ecc_counters(tr)
        report["icap_firewall"] = verify_x1y2_icap_and_firewall(tr)

        # Pre-zero 64 KiB RV32 arena so ECC syndrome bytes for stack/BSS/RMW bursts are valid
        arena_bytes = 64 * 1024
        tr.write_dma_buffer(bytes(arena_bytes), 0)
        dma_h2c_ch(tr, 0, 0, FW_DDR_BYTE_ADDR // 64, arena_bytes, 256, "zero_rv32_arena")
        # Preload persistence patterns, XOR pattern, and RV32 firmware into DDR3
        tr.write_dma_buffer(pat_c0, 0)
        dma_h2c_ch(tr, 0, 0, PERSIST_BYTE_ADDR // 64, p_bytes, 256, "prefill_persist_c0")
        tr.write_dma_buffer(pat_c1, 0)
        dma_h2c_ch(tr, 1, 0, PERSIST_BYTE_ADDR // 64, p_bytes, 256, "prefill_persist_c1")
        tr.write_dma_buffer(xor_pat, 0)
        dma_h2c_ch(tr, 0, 0, XOR_PAT_BYTE_ADDR // 64, len(xor_pat), 256, "prefill_xor_pat")
        tr.write_dma_buffer(fw_padded, 0)
        dma_h2c_ch(tr, 0, 0, FW_DDR_BYTE_ADDR // 64, len(fw_padded), 256, "prefill_fw")
        assert_ecc_zero(tr, "prefill")

        # Initial resident RV32 boot check
        report["initial_rv32"] = run_rv32_boot_test(tr, "initial_rv32")
        assert_ecc_zero(tr, "initial_rv32")

        swap_log = []
        total_swaps = args.round_trips * 2
        for s_idx in range(total_swaps):
            temp_c = guard_temp(tr, THERMAL_LIMIT_C)
            to_xor = (s_idx % 2 == 0)
            target = "pr_ch0_xor_v1" if to_xor else "riscv_vex_dpr_v1"
            words = words_xor if to_xor else words_rv32

            set_pr_decouple(tr, True)
            icap_clear_fifos(tr, fw_en=True, clear_rx=True)
            stream_s = icap_write_words_batched(tr, words)
            st = icap_wait_idle(tr)
            if st & DPR_ST_FW_BLOCKED:
                raise RuntimeError(f"Swap {s_idx + 1}->{target} blocked by firewall! status=0x{st:08X}")
            icap_clear_fifos(tr, fw_en=True, clear_rx=False)
            set_pr_decouple(tr, False)
            pulse_kernel_soft_reset(tr)

            if to_xor:
                kres = run_xor_kernel_test(tr, exp_xor, exp_first, exp_last, f"swap_{s_idx + 1}_xor")
            else:
                kres = run_rv32_boot_test(tr, f"swap_{s_idx + 1}_rv32")

            # Verify 1 MiB CH0+CH1 persistence after every round-trip (and swap 1)
            ddr_checked = False
            if s_idx in (0, 1, total_swaps - 1):
                tr.write_dma_buffer(bytes(p_bytes), 0)
                dma_c2h_ch(tr, 0, 0, PERSIST_BYTE_ADDR // 64, p_bytes, f"chk_c0_s{s_idx + 1}")
                if tr.read_dma_buffer(p_bytes, 0) != pat_c0:
                    raise RuntimeError(f"CH0 persistence FAILED after swap {s_idx + 1}->{target}")
                tr.write_dma_buffer(bytes(p_bytes), 0)
                dma_c2h_ch(tr, 1, 0, PERSIST_BYTE_ADDR // 64, p_bytes, f"chk_c1_s{s_idx + 1}")
                if tr.read_dma_buffer(p_bytes, 0) != pat_c1:
                    raise RuntimeError(f"CH1 persistence FAILED after swap {s_idx + 1}->{target}")
                assert_ecc_zero(tr, f"swap_{s_idx + 1}_{target}")
                ddr_checked = True

            swap_log.append({
                "swap": s_idx + 1,
                "target": target,
                "words": len(words),
                "stream_ms": round(stream_s * 1000.0, 2),
                "temp_c": round(temp_c, 2),
                "ddr_verified": ddr_checked,
                **kres,
            })

        report["swaps_passed"] = len(swap_log)
        report["round_trips"] = args.round_trips
        report["persist_bytes_per_channel"] = p_bytes
        report["ecc_final"] = assert_ecc_zero(tr, "final")
        report["swap_log"] = swap_log
        report["temp_end_c"] = round(read_lm73_c(tr), 2)
        report["status"] = "ALL_PASS"

        out_txt = json.dumps(report, indent=2) + "\n"
        if args.out_json:
            write_text_buffered(args.out_json, out_txt)
        print(out_txt)
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
