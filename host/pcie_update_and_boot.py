#!/usr/bin/env python3
"""Standalone Pure-PCIe Update-Slot BPI Flash Programmer & Live ICAPE2 MultiBoot Tool.

Operates strictly over the Windows KMDF PCIe driver (\\\\.\\OpenXC7Socket0) with ZERO JTAG,
ZERO usbipd, ZERO openocd, and ZERO external repository imports (reuses standalone
Win32PcieBar0DmaTransport and LM73/REG constants from sibling hil_verify_vec_mac.py).

Hardware-protects Golden Slot (word < 0x00C0_0000, including Block 0 Golden header
0x0000_0000 and Block 95 XAPP1247 Barrier 1 0x00BE_0000) and writes EXCLUSIVELY to
Update Slot (byte 0x0180_0000 / BPI x16 word 0x00C0_0000) with UG470 Fallback +
TIMER_CFG_MON watchdog + hardware CRC32C verification.

NOTE: Uses buffered open(..., "rb"/"wb"/"w") rather than Path.read_bytes()/write_bytes()
because Python 3.14 on Windows throws OSError [Errno 22] for buffering=0 reads over
\\\\wsl.localhost\\... 9p mounts on large files.
"""
from __future__ import annotations

import argparse
from collections.abc import Callable, Sequence
import hashlib
import json
from pathlib import Path
import struct
import sys
import time
from typing import Any

import numpy as np

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

from pcie_transport import create_pcie_transport  # noqa: E402
from hil_verify_vec_mac import (  # noqa: E402
    DEFAULT_WIN32_DEVICE_PATH,
    REG_CAPS,
    REG_COMPUTE_ID,
    REG_DDR3_STATUS,
    REG_DMA_ID,
    REG_MAGIC,
    REG_SOCK_STATUS,
    REG_STATUS,
    SOC_MAGIC_P8D3,
    Win32PcieBar0DmaTransport,
    guard_temp,
    read_lm73_c,
)

# Live EP cfg_dcommand readback (BAR0 0x060, low 16 bits) & Track 2 restore CSR (BAR0 0x388)
REG_PCIE_DCMD = 0x060
REG_PCIE_DCMD_RESTORE = 0x388
PCIE_DCMD_RESTORE_KEY = 0x5A3C

# Unified P8D3 BPI x16 NOR Flash & ICAPE2 MultiBoot CSR window (0x300..0x328)
UNIFIED_SOC_BPI_CSR_BASE = 0x300
UPDATE_SLOT_BYTE_ADDR = 0x0180_0000
UPDATE_SLOT_WORD_ADDR = UPDATE_SLOT_BYTE_ADDR >> 1  # 0x00C0_0000 (16-bit word address)
BARRIER1_WORD_ADDR = 0x00BE_0000                    # Block 95 (byte 0x017C_0000)
MT28GU512_BLOCK_WORDS = 0x0002_0000                 # 128 K words = 256 KiB erase block
MT28GU512_BUF_WORDS = 512                           # 512 words = 1 KiB buffered write page
ICAP_ARM_KEY = 0x49505247                           # ASCII "IPRG"
TIMER_CFG_MON_VAL = 0x4028_0000                     # bit 30=TIMER_CFG_MON, ~10.3s watchdog
THERMAL_REDLINE_C = 70.0

OP_RDSTATUS = 1
OP_RDARRAY = 2
OP_RDID = 3
OP_CLRSTATUS = 4
OP_UNLOCK = 5
OP_ERASE = 6
OP_PROGRAM = 7
OP_RAW_WR = 8

CMD_BUFFERED_PRG = 0x00E9
CMD_CONFIRM = 0x00D0

# Compute Socket v1 discovery CSR offsets (BAR0 0x800..0x80C)
S_MAGIC = 0x800
S_ABI_VER = 0x804
S_VENDOR_ID = 0x808
S_KERNEL_ID = 0x80C
EXPECTED_SOCK_MAGIC = 0x534F434B

_BITREV8 = bytes(int(f"{b:08b}"[::-1], 2) for b in range(256))


def _make_crc_tables() -> tuple[list[int], list[list[int]]]:
    poly = 0x82F63B78
    tbl8: list[int] = []
    for b0 in range(256):
        c = b0
        for _ in range(8):
            c = (c >> 1) ^ poly if (c & 1) else (c >> 1)
        tbl8.append(c)
    tbl5: list[list[int]] = []
    for r5 in range(32):
        row: list[int] = []
        for x in range(32):
            c = x ^ r5
            for _ in range(5):
                c = (c >> 1) ^ poly if (c & 1) else (c >> 1)
            row.append(c)
        tbl5.append(row)
    return tbl8, tbl5


_CRC_TBL8, _CRC_TBL5 = _make_crc_tables()


def read_bytes_buffered(path: Path) -> bytes:
    with open(path, "rb") as f:
        return f.read()


def write_bytes_buffered(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "wb") as f:
        f.write(data)


def write_text_buffered(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)


def extract_xilinx_bit_payload(bit_bytes: bytes) -> bytes:
    """Parse a Xilinx 7-series .bit header and return the raw configuration stream ('e')."""
    if len(bit_bytes) < 16:
        raise ValueError("Invalid Xilinx .bit header (file too short)")
    hdr_len = struct.unpack_from(">H", bit_bytes, 0)[0]
    if hdr_len != 9 or len(bit_bytes) < 2 + hdr_len + 2:
        raise ValueError("Invalid Xilinx .bit header magic (expected 9-byte preamble)")
    idx = 2 + hdr_len
    key_len = struct.unpack_from(">H", bit_bytes, idx)[0]
    if key_len != 1:
        raise ValueError(f"Unexpected Xilinx .bit key length {key_len}")
    idx += 2
    while idx < len(bit_bytes):
        tag = bit_bytes[idx]
        idx += 1
        if tag in (0x61, 0x62, 0x63, 0x64):
            length = struct.unpack_from(">H", bit_bytes, idx)[0]
            idx += 2 + length
        elif tag == 0x65:
            length = struct.unpack_from(">I", bit_bytes, idx)[0]
            idx += 4
            payload = bit_bytes[idx : idx + length]
            if len(payload) != length:
                raise ValueError(f"Truncated .bit payload: expected {length} bytes, got {len(payload)}")
            return payload
        else:
            raise ValueError(f"Unexpected Xilinx .bit tag 0x{tag:02X} at offset {idx - 1}")
    raise ValueError("Missing bitstream payload tag 'e' (0x65) in .bit file")


def compute_xilinx_7s_crc(raw_payload: bytes) -> tuple[int, list[tuple[int, int, int]]]:
    """Walk Xilinx 7-series config stream, computing running CRC32C and reporting all CRC writes."""
    sync_pos = raw_payload.find(b"\xaa\x99\x55\x66")
    if sync_pos < 0:
        raise ValueError("Missing 0xAA995566 sync word")
    p = sync_pos + 4
    n = len(raw_payload)
    crc = 0
    last_reg = 0
    crc_checks: list[tuple[int, int, int]] = []
    tbl8 = _CRC_TBL8
    tbl5 = _CRC_TBL5

    while p + 4 <= n:
        w = struct.unpack_from(">I", raw_payload, p)[0]
        p += 4
        if w == 0x20000000:
            continue
        t = (w >> 29) & 7
        op = (w >> 27) & 3
        if t == 1:
            reg = (w >> 13) & 0x1F
            cnt = w & 0x7FF
            last_reg = reg
            if op == 2:
                t5_r = tbl5[reg]
                for k in range(cnt):
                    val = struct.unpack_from(">I", raw_payload, p + 4 * k)[0]
                    if reg == 4 and val == 7:  # CMD=RCRC
                        crc = 0
                    elif reg == 0:  # CRC write
                        crc_checks.append(((p + 4 * k) // 4, val, crc))
                    else:
                        c = crc ^ val
                        c = tbl8[c & 0xFF] ^ (c >> 8)
                        c = tbl8[c & 0xFF] ^ (c >> 8)
                        c = tbl8[c & 0xFF] ^ (c >> 8)
                        c = tbl8[c & 0xFF] ^ (c >> 8)
                        crc = t5_r[c & 0x1F] ^ (c >> 5)
            p += 4 * cnt
        elif t == 2:
            cnt = w & 0x7FFFFFF
            if op == 2:
                t5_r = tbl5[last_reg]
                vals = struct.unpack_from(f">{cnt}I", raw_payload, p)
                c = crc
                for val in vals:
                    c ^= val
                    c = tbl8[c & 0xFF] ^ (c >> 8)
                    c = tbl8[c & 0xFF] ^ (c >> 8)
                    c = tbl8[c & 0xFF] ^ (c >> 8)
                    c = tbl8[c & 0xFF] ^ (c >> 8)
                    c = t5_r[c & 0x1F] ^ (c >> 5)
                crc = c
            p += 4 * cnt
        else:
            raise ValueError(f"Unexpected packet header 0x{w:08X} at word {(p - 4) // 4}")
    return crc, crc_checks


def patch_bitstream_for_multiboot_crc(src_bit_bytes: bytes) -> tuple[bytes, dict[str, Any]]:
    """Patch raw Xilinx 7-series bitstream payload for Fallback + Watchdog + Hardware CRC32C."""
    raw = extract_xilinx_bit_payload(src_bit_bytes)
    if len(raw) % 4 != 0:
        raise ValueError(f"Bitstream payload length {len(raw)} is not a multiple of 4")
    n_words = len(raw) // 4
    words = list(struct.unpack(f">{n_words}I", raw))

    # 1. Patch header TIMER (before RCRC): T1 Write TIMER (0x30022001), val 0 -> TIMER_CFG_MON_VAL
    timer_hits = 0
    timer_word_idx = -1
    for i in range(12, 48):
        if words[i] == 0x30022001 and words[i + 1] == 0x00000000:
            words[i + 1] = TIMER_CFG_MON_VAL
            timer_word_idx = i + 1
            timer_hits += 1
            break
    if timer_hits != 1:
        raise RuntimeError(f"Expected 1 header TIMER write, got {timer_hits}")

    # 2. Patch BOTH header and tail CTL0 writes: 0x00000501 -> 0x00000101 (ConfigFallback = ENABLE)
    ctl0_hits = 0
    ctl0_indices: list[int] = []
    for i in range(n_words - 1):
        if words[i] == 0x3000A001 and words[i + 1] == 0x00000501:
            words[i + 1] = 0x00000101
            ctl0_indices.append(i)
            ctl0_hits += 1
    if ctl0_hits != 2:
        raise RuntimeError(f"Expected 2 CTL0=0x501 writes (header+tail), got {ctl0_hits}")

    # 3. Replace post-FDRI RCRC write (before GRESTORE 0x0000000A) with real CRC32C check
    tail_rcrc_idx = None
    for i in range(n_words - 600, n_words - 4):
        if (
            words[i] == 0x30008001
            and words[i + 1] == 0x00000007
            and 0x0000000A in words[i + 2 : i + 10]
        ):
            tail_rcrc_idx = i
            break
    if tail_rcrc_idx is None:
        raise RuntimeError("Could not locate post-FDRI RCRC before GRESTORE")

    words[tail_rcrc_idx] = 0x30000001  # Type 1 Write 1 word to CRC register (0x00)
    words[tail_rcrc_idx + 1] = 0x00000000
    tmp_bytes = struct.pack(f">{n_words}I", *words)
    _end_crc, checks = compute_xilinx_7s_crc(tmp_bytes)
    if len(checks) != 1 or checks[0][0] != tail_rcrc_idx + 1:
        raise RuntimeError(f"Unexpected CRC check list: {checks}")
    real_crc = checks[0][2]
    words[tail_rcrc_idx + 1] = real_crc

    final_bytes = struct.pack(f">{n_words}I", *words)
    _end_crc2, checks2 = compute_xilinx_7s_crc(final_bytes)
    if len(checks2) != 1 or checks2[0][1] != real_crc or checks2[0][2] != real_crc:
        raise RuntimeError(f"CRC32C self-verify failed: {checks2}")

    meta = {
        "payload_bytes": len(final_bytes),
        "timer_word_idx": timer_word_idx,
        "timer_cfg_mon": f"0x{TIMER_CFG_MON_VAL:08X}",
        "ctl0_word_indices": ctl0_indices,
        "ctl0_value": "0x00000101",
        "crc_word_idx": tail_rcrc_idx + 1,
        "crc32c_hex": f"0x{real_crc:08X}",
        "hardware_crc32c_verified": True,
    }
    print(
        f"Patched BPI payload OK: len={len(final_bytes):,} B, TIMER=0x{TIMER_CFG_MON_VAL:08X}, "
        f"CTL0=0x00000101 (ConfigFallback=ENABLE x2 @ {ctl0_indices}), "
        f"real CRC32C @ word {tail_rcrc_idx + 1} = 0x{real_crc:08X} (VERIFIED)",
        flush=True,
    )
    return final_bytes, meta


def raw_payload_to_bpi_x16_words(payload: bytes) -> np.ndarray:
    """Convert raw Xilinx 7-series config bytes to per-byte bit-reversed BPI x16 uint16 words."""
    if len(payload) & 1:
        payload = payload + b"\xff"
    swapped = payload.translate(_BITREV8)
    return np.frombuffer(swapped, dtype=">u2").astype(np.uint16, copy=True)


class BpiFlashUpdater:
    """Host controller for safe Update-slot BPI x16 programming and ICAPE2 MultiBoot."""

    def __init__(self, transport: Win32PcieBar0DmaTransport, *, csr_base: int = UNIFIED_SOC_BPI_CSR_BASE) -> None:
        self.transport = transport
        self.csr_base = int(csr_base)

    def _exec_bpi_op(self, op: int, word_addr: int, wdata: int = 0, *, timeout_s: float = 3.0) -> tuple[int, int, int]:
        base = self.csr_base
        self.transport.write32(base + 0x00, int(word_addr) & 0x1FFFFFF)
        if op in (OP_PROGRAM, OP_RAW_WR):
            self.transport.write32(base + 0x04, int(wdata) & 0xFFFF)
        self.transport.write32(base + 0x0C, 0x10 | (op & 0x0F))

        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            ctrl = self.transport.read32(base + 0x0C)
            if (ctrl & 0x01) == 0 and (ctrl & 0x02):
                rd = self.transport.read32(base + 0x08)
                return rd & 0xFFFF, (rd >> 16) & 0xFFFF, ctrl
            time.sleep(0.0005)
        raise TimeoutError(f"BPI operation op={op} word_addr=0x{word_addr:07X} timed out")

    def read_flash_id(self) -> tuple[int, int]:
        mfg, _st0, ctrl0 = self._exec_bpi_op(OP_RDID, 0x0000000)
        dev, _st1, ctrl1 = self._exec_bpi_op(OP_RDID, 0x0000001)
        if (ctrl0 & 0x04) or (ctrl1 & 0x04):
            raise RuntimeError(f"BPI RDID reported hardware error: ctrl=0x{ctrl0:X}/0x{ctrl1:X}")
        return mfg, dev

    def read_words(self, word_addr: int, count: int) -> list[int]:
        out: list[int] = []
        for offset in range(int(count)):
            val, _sr, ctrl = self._exec_bpi_op(OP_RDARRAY, int(word_addr) + offset)
            if ctrl & 0x04:
                raise RuntimeError(f"BPI read failed at word 0x{int(word_addr) + offset:07X}")
            out.append(val)
        return out

    def verify_golden_guard(self) -> dict[str, Any]:
        golden_pre = self.read_words(0x0000000, 32)
        barrier1_pre = self.read_words(BARRIER1_WORD_ADDR, 32)
        if golden_pre[24:26] != [0x5599, 0xAA66]:
            raise RuntimeError(f"Golden sync word mismatch before flash: {[hex(x) for x in golden_pre[24:26]]}")
        if barrier1_pre[24:26] != [0x5599, 0xAA66]:
            raise RuntimeError(f"Barrier 1 sync word mismatch before flash: {[hex(x) for x in barrier1_pre[24:26]]}")
        _r, _s, ctrl_guard = self._exec_bpi_op(OP_ERASE, 0x0000000)
        if (ctrl_guard & 0x04) == 0:
            raise RuntimeError(f"CRITICAL: Hardware Golden guard did NOT block OP_ERASE 0x0: ctrl=0x{ctrl_guard:X}")
        self._exec_bpi_op(OP_RDARRAY, 0x0000000)
        return {
            "golden_sync": [f"0x{x:04X}" for x in golden_pre[24:26]],
            "barrier1_sync": [f"0x{x:04X}" for x in barrier1_pre[24:26]],
            "erase_block_ctrl": f"0x{ctrl_guard:08X}",
        }

    def program_update_slot(
        self,
        words: Sequence[int] | np.ndarray,
        *,
        word_base: int = UPDATE_SLOT_WORD_ADDR,
        buffered: bool = True,
        verify: bool = True,
        progress_cb: Callable[[int, int], None] | None = None,
    ) -> dict[str, int]:
        base = int(word_base)
        if base < UPDATE_SLOT_WORD_ADDR:
            raise ValueError(
                f"Refusing to mutate Golden region word_base=0x{base:07X} < 0x{UPDATE_SLOT_WORD_ADDR:07X}"
            )
        arr = np.asarray(words, dtype=np.uint16).reshape(-1)
        n_words = int(arr.size)
        if n_words == 0:
            raise ValueError("Refusing to program empty BPI image")
        if base + n_words > (1 << 25):
            raise ValueError(f"Image exceeds 64 MiB Flash capacity: end word 0x{base + n_words:X}")

        self._exec_bpi_op(OP_CLRSTATUS, base)
        first_blk = (base // MT28GU512_BLOCK_WORDS) * MT28GU512_BLOCK_WORDS
        last_blk = ((base + n_words - 1) // MT28GU512_BLOCK_WORDS) * MT28GU512_BLOCK_WORDS
        blocks = list(range(first_blk, last_blk + 1, MT28GU512_BLOCK_WORDS))

        for blk_addr in blocks:
            _r0, _s0, c_unl = self._exec_bpi_op(OP_UNLOCK, blk_addr)
            if c_unl & 0x04:
                raise RuntimeError(f"BPI block unlock blocked/failed at 0x{blk_addr:07X}")
            _r1, sr1, c_ers = self._exec_bpi_op(OP_ERASE, blk_addr, timeout_s=5.0)
            if c_ers & 0x04:
                raise RuntimeError(f"BPI block erase failed at 0x{blk_addr:07X} (sr=0x{sr1:04X})")

        word_list = arr.tolist()
        csr_base = self.csr_base
        if buffered:
            offset = 0
            while offset < n_words:
                w_addr = base + offset
                blk_addr = (w_addr // MT28GU512_BLOCK_WORDS) * MT28GU512_BLOCK_WORDS
                region_rem = MT28GU512_BUF_WORDS - (w_addr % MT28GU512_BUF_WORDS)
                chunk_len = min(n_words - offset, region_rem)
                chunk_words = word_list[offset : offset + chunk_len]
                if all(w == 0xFFFF for w in chunk_words):
                    offset += chunk_len
                    if progress_cb is not None:
                        progress_cb(offset, n_words)
                    continue

                b_ops: list[tuple[int, int, int, int]] = []

                def _push_bpi(op_code: int, addr_w: int, data_w: int | None = None) -> None:
                    b_ops.append((1, csr_base + 0x00, int(addr_w) & 0x1FFFFFF, 0))
                    if data_w is not None:
                        b_ops.append((1, csr_base + 0x04, int(data_w) & 0xFFFF, 0))
                    b_ops.append((1, csr_base + 0x0C, 0x10 | (op_code & 0x0F), 0))
                    b_ops.append((2, csr_base + 0x0C, 0x02, 0x03))

                _push_bpi(OP_CLRSTATUS, blk_addr)
                _push_bpi(OP_RAW_WR, blk_addr, CMD_BUFFERED_PRG)
                _push_bpi(OP_RAW_WR, blk_addr, chunk_len - 1)
                for k, wv in enumerate(chunk_words):
                    _push_bpi(OP_RAW_WR, w_addr + k, wv)
                _push_bpi(OP_RAW_WR, blk_addr, CMD_CONFIRM)
                res_ops = self.transport.bar0_batch(b_ops)
                for idx_op, (op_t, _off, _v, _m) in enumerate(b_ops):
                    if op_t == 2 and (res_ops[idx_op] & 0x04):
                        raise RuntimeError(
                            f"BPI batched 0x00E9 op error at 0x{w_addr:07X} (ctrl=0x{res_ops[idx_op]:08X})"
                        )

                deadline = time.monotonic() + 3.0
                while time.monotonic() < deadline:
                    sr_rd, _sr_hi, c_st = self._exec_bpi_op(OP_RDSTATUS, blk_addr)
                    if (c_st & 0x04) == 0 and (sr_rd & 0x0080):
                        if sr_rd & 0x003A:
                            raise RuntimeError(
                                f"BPI 0x00E9 buffered program error at 0x{w_addr:07X} (sr=0x{sr_rd:04X})"
                            )
                        break
                    time.sleep(0.0005)
                else:
                    raise TimeoutError(f"BPI 0x00E9 buffered program timed out at 0x{w_addr:07X}")
                offset += chunk_len
                if progress_cb is not None:
                    progress_cb(offset, n_words)
        else:
            for idx, word_val in enumerate(word_list):
                if word_val != 0xFFFF:
                    w_addr = base + idx
                    _rp, srp, cp = self._exec_bpi_op(OP_PROGRAM, w_addr, word_val)
                    if cp & 0x04:
                        raise RuntimeError(f"BPI program failed at 0x{w_addr:07X} (sr=0x{srp:04X})")
                if progress_cb is not None and (idx & 0x3FF) == 0:
                    progress_cb(idx + 1, n_words)

        if verify:
            v_chunk = 256
            for start in range(0, n_words, v_chunk):
                end = min(n_words, start + v_chunk)
                v_ops: list[tuple[int, int, int, int]] = []
                for idx in range(start, end):
                    v_ops.append((1, csr_base + 0x00, int(base + idx) & 0x1FFFFFF, 0))
                    v_ops.append((1, csr_base + 0x0C, 0x10 | OP_RDARRAY, 0))
                    v_ops.append((2, csr_base + 0x0C, 0x02, 0x03))
                    v_ops.append((0, csr_base + 0x08, 0, 0))
                v_res = self.transport.bar0_batch(v_ops)
                for loc in range(end - start):
                    ctrl_v = v_res[loc * 4 + 2]
                    got = v_res[loc * 4 + 3] & 0xFFFF
                    expected = word_list[start + loc]
                    if (ctrl_v & 0x04) or got != expected:
                        raise RuntimeError(
                            f"BPI verify mismatch at word 0x{base + start + loc:07X}: "
                            f"expected 0x{expected:04X}, got 0x{got:04X}"
                        )

        return {
            "word_base": base,
            "words_written": n_words,
            "blocks_erased": len(blocks),
            "buffered": int(buffered),
            "verified": int(verify),
        }

    def trigger_multiboot(self, boot_byte_addr: int = UPDATE_SLOT_BYTE_ADDR) -> None:
        addr = int(boot_byte_addr) & 0xFFFFFFFF
        if (addr & 1) != 0 or (addr < UPDATE_SLOT_BYTE_ADDR and addr != 0):
            raise ValueError(f"Invalid MultiBoot byte address 0x{addr:08X}")
        wbstar_word_addr = addr >> 1
        base = self.csr_base
        self.transport.write32(base + 0x20, wbstar_word_addr)
        self.transport.write32(base + 0x24, ICAP_ARM_KEY)
        armed = self.transport.read32(base + 0x24)
        if armed != 1:
            raise RuntimeError(f"ICAPE2 arming key was rejected by hardware (armed={armed})")
        self.transport.write32(base + 0x28, 0x00000001)


def _parse_int(val: str | None) -> int | None:
    if val is None:
        return None
    return int(val, 0)


def restore_ep_dcmd_if_supported(tr: Any, target_dcmd: int, *, timeout_s: float = 0.2) -> dict[str, Any]:
    """Restore EP PCIe Device Control (cfg_dcommand[14:0]) via BAR0 0x388 if supported."""
    target_masked = int(target_dcmd) & 0x7FFF
    cap = int(tr.read32(REG_PCIE_DCMD_RESTORE)) & 0xFFFFFFFF
    if (cap & 0xFFFF0001) != ((PCIE_DCMD_RESTORE_KEY << 16) | 0x0001):
        return {
            "supported": False,
            "ok": False,
            "cap_reg": f"0x{cap:08X}",
            "target_dcmd": f"0x{target_masked:04X}",
            "reason": "bitstream_missing_dcmd_restore_csr",
        }

    dcmd_before_restore = int(tr.read32(REG_PCIE_DCMD)) & 0xFFFF
    tr.write32(REG_PCIE_DCMD_RESTORE, (PCIE_DCMD_RESTORE_KEY << 16) | target_masked)

    deadline = time.monotonic() + float(timeout_s)
    st = int(tr.read32(REG_PCIE_DCMD_RESTORE)) & 0xFFFFFFFF
    while (st & 0x02) != 0 and time.monotonic() < deadline:
        time.sleep(0.001)
        st = int(tr.read32(REG_PCIE_DCMD_RESTORE)) & 0xFFFFFFFF

    poll_timed_out = (st & 0x02) != 0
    done_sticky = bool(st & 0x04)
    timeout_sticky = bool(st & 0x08)
    dcmd_after = int(tr.read32(REG_PCIE_DCMD)) & 0xFFFF
    ok = (not poll_timed_out) and (not timeout_sticky) and (dcmd_after == target_masked)
    return {
        "supported": True,
        "ok": ok,
        "cap_reg": f"0x{cap:08X}",
        "status_reg": f"0x{st:08X}",
        "target_dcmd": f"0x{target_masked:04X}",
        "dcmd_before_restore": f"0x{dcmd_before_restore:04X}",
        "dcmd_after": f"0x{dcmd_after:04X}",
        "busy": poll_timed_out,
        "poll_timed_out": poll_timed_out,
        "done_sticky": done_sticky,
        "timeout_sticky": timeout_sticky,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Pure-PCIe Update-Slot BPI Flash Programmer & Live ICAPE2 MultiBoot Tool"
    )
    parser.add_argument("--device", default=DEFAULT_WIN32_DEVICE_PATH, help="Win32 device path or Linux PCI BDF")
    parser.add_argument("--backend", choices=("auto", "win32", "vfio", "sysfs"), default="auto", help="PCIe transport backend")
    parser.add_argument("--bit", type=Path, default=None, help="Source Xilinx 7-series .bit file")
    parser.add_argument("--save-bin", type=Path, default=None, help="Optional path to save patched _bpi_crc.bin")
    parser.add_argument("--report", type=Path, default=None, help="Optional path to write JSON report")
    parser.add_argument("--prepare-only", action="store_true", help="Offline patch & CRC32C self-verify only")
    parser.add_argument("--status", action="store_true", help="Print read-only PCIe/BPI/Socket/LM73 status")
    parser.add_argument("--flash-update-slot", action="store_true", help="Program Update Slot 0x0180_0000 via PCIe")
    parser.add_argument("--no-verify", action="store_true", help="Skip 100%% Flash readback verify")
    parser.add_argument("--multiboot-update", action="store_true", help="Trigger ICAPE2 MultiBoot -> 0x0180_0000")
    parser.add_argument("--multiboot-golden", action="store_true", help="Trigger ICAPE2 MultiBoot -> 0x0000_0000")
    parser.add_argument("--expect-vendor", type=str, default=None, help="Expected SOCK_VENDOR hex after MultiBoot")
    parser.add_argument("--expect-kid", type=str, default=None, help="Expected SOCK_KERNEL_ID hex after MultiBoot")
    parser.add_argument("--wait-s", type=float, default=15.0, help="PCIe recovery timeout after MultiBoot (s)")
    parser.add_argument(
        "--restore-dcmd",
        type=str,
        default=None,
        help="Standalone test: restore EP cfg_dcommand via BAR0 0x388 (e.g. 0x2030)",
    )
    args = parser.parse_args(argv)

    exp_vendor = _parse_int(args.expect_vendor)
    exp_kid = _parse_int(args.expect_kid)

    report: dict[str, Any] = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "transport": "PURE_PCIE_BPI_UPDATE_SLOT_ICAPE2_MULTIBOOT",
        "jtag_used": False,
        "slot": "UPDATE_SLOT_ONLY",
        "byte_addr": f"0x{UPDATE_SLOT_BYTE_ADDR:08X}",
        "word_addr": f"0x{UPDATE_SLOT_WORD_ADDR:07X}",
    }

    bpi_words: np.ndarray | None = None
    if args.bit is not None:
        src_bytes = read_bytes_buffered(args.bit)
        patched_payload, patch_meta = patch_bitstream_for_multiboot_crc(src_bytes)
        if args.save_bin is not None:
            write_bytes_buffered(args.save_bin, patched_payload)
            report["saved_bpi_bin"] = str(args.save_bin)
        bpi_words = raw_payload_to_bpi_x16_words(patched_payload)
        report["source_bit"] = str(args.bit)
        report["source_bit_bytes"] = len(src_bytes)
        report["source_bit_sha256"] = hashlib.sha256(src_bytes).hexdigest()
        report["payload_sha256"] = hashlib.sha256(patched_payload).hexdigest()
        report["bpi_words_count"] = int(bpi_words.size)
        report["bpi_words_sha256"] = hashlib.sha256(bpi_words.tobytes()).hexdigest()
        report["patch_meta"] = patch_meta
        report["hardware_crc32c_verified"] = bool(patch_meta["hardware_crc32c_verified"])
        print(
            f"Prepared BPI x16 image: {bpi_words.size:,} words ({bpi_words.size * 2 / 1e6:.2f} MB), "
            f"payload_sha256={report['payload_sha256'][:16]}...",
            flush=True,
        )

    if args.prepare_only:
        if args.report is not None:
            write_text_buffered(args.report, json.dumps(report, indent=2) + "\n")
        print("PREPARE_ONLY_PASS", flush=True)
        return 0

    if args.flash_update_slot and bpi_words is None:
        raise SystemExit("--flash-update-slot requires --bit <path>")

    with create_pcie_transport(args.device, backend=args.backend) as tr:
        bpi = BpiFlashUpdater(tr, csr_base=UNIFIED_SOC_BPI_CSR_BASE)

        if args.status or not (args.flash_update_slot or args.multiboot_update or args.multiboot_golden or args.restore_dcmd is not None):
            magic = tr.read32(REG_MAGIC)
            pcb_c = guard_temp(tr, THERMAL_REDLINE_C)
            mfg, dev = bpi.read_flash_id()
            report["status"] = {
                "pci_info": tr.get_info(),
                "magic": f"0x{magic:08X}",
                "caps": f"0x{tr.read32(REG_CAPS):08X}",
                "status": f"0x{tr.read32(REG_STATUS):08X}",
                "ddr3_status": f"0x{tr.read32(REG_DDR3_STATUS):08X}",
                "dma_id": f"0x{tr.read32(REG_DMA_ID):08X}",
                "compute_id": f"0x{tr.read32(REG_COMPUTE_ID):08X}",
                "sock_status": f"0x{tr.read32(REG_SOCK_STATUS):08X}",
                "sock_magic": f"0x{tr.read32(S_MAGIC):08X}",
                "sock_vendor": f"0x{tr.read32(S_VENDOR_ID):08X}",
                "sock_kid": f"0x{tr.read32(S_KERNEL_ID):08X}",
                "pcie_dcmd": f"0x{tr.read32(REG_PCIE_DCMD) & 0xFFFF:04X}",
                "bpi_flash_id": [f"0x{mfg:04X}", f"0x{dev:04X}"],
                "lm73_pcb_c": round(pcb_c, 2),
            }

        if args.flash_update_slot:
            assert bpi_words is not None
            magic_pre = tr.read32(REG_MAGIC)
            if magic_pre != SOC_MAGIC_P8D3:
                raise RuntimeError(f"Expected P8D3 MAGIC 0x{SOC_MAGIC_P8D3:08X}, got 0x{magic_pre:08X}")
            pcb_start = guard_temp(tr, THERMAL_REDLINE_C)
            mfg, dev = bpi.read_flash_id()
            if (mfg, dev) != (0x0089, 0x887E):
                raise RuntimeError(f"Unexpected BPI Flash ID (0x{mfg:04X}, 0x{dev:04X}); expected (0x0089, 0x887E)")
            guard_pre = bpi.verify_golden_guard()
            print(
                f"BPI ID=(0x{mfg:04X}, 0x{dev:04X}), Golden/Barrier1 guard ACTIVE "
                f"(erase blocked ctrl={guard_pre['erase_block_ctrl']}), LM73={pcb_start:.2f}C",
                flush=True,
            )

            t0 = time.monotonic()
            last_pct = [-1]

            def _prog_cb(done_w: int, total_w: int) -> None:
                pct = (done_w * 100) // max(1, total_w)
                if pct >= last_pct[0] + 10 or done_w == total_w:
                    last_pct[0] = pct
                    pcb = guard_temp(tr, THERMAL_REDLINE_C)
                    print(
                        f"  [Update Slot 0x0180_0000] {pct:3d}% "
                        f"({done_w:,}/{total_w:,} words, {time.monotonic() - t0:.1f}s, pcb={pcb:.2f}C)",
                        flush=True,
                    )

            print(
                f"Programming Update Slot ONLY (byte 0x{UPDATE_SLOT_BYTE_ADDR:08X}, "
                f"word 0x{UPDATE_SLOT_WORD_ADDR:07X}, {bpi_words.size:,} words, "
                f"0x00E9 buffered, verify={not args.no_verify}) over pure PCIe...",
                flush=True,
            )
            prog_res = bpi.program_update_slot(
                bpi_words,
                word_base=UPDATE_SLOT_WORD_ADDR,
                buffered=True,
                verify=not args.no_verify,
                progress_cb=_prog_cb,
            )
            elapsed_s = round(time.monotonic() - t0, 2)
            pcb_end = guard_temp(tr, THERMAL_REDLINE_C)

            head_rd = bpi.read_words(UPDATE_SLOT_WORD_ADDR, 32)
            tail_rd = bpi.read_words(UPDATE_SLOT_WORD_ADDR + int(bpi_words.size) - 16, 16)
            if head_rd != bpi_words[:32].tolist():
                raise RuntimeError("Update Slot head 32-word verify mismatch!")
            if tail_rd != bpi_words[-16:].tolist():
                raise RuntimeError("Update Slot tail 16-word verify mismatch!")

            golden_post = bpi.read_words(0x0000000, 32)
            barrier1_post = bpi.read_words(BARRIER1_WORD_ADDR, 32)
            if golden_post[24:26] != [0x5599, 0xAA66]:
                raise RuntimeError("Golden sync word changed after Update Slot write!")
            if barrier1_post[24:26] != [0x5599, 0xAA66]:
                raise RuntimeError("Barrier 1 sync word changed after Update Slot write!")

            report["flash_update_slot"] = {
                "program_result": prog_res,
                "elapsed_s": elapsed_s,
                "pcb_start_c": round(pcb_start, 2),
                "pcb_end_c": round(pcb_end, 2),
                "guard_pre": guard_pre,
                "head32_ok": True,
                "tail16_ok": True,
            }
            report["golden_and_barrier1_untouched"] = True
            print(
                f"FLASH_UPDATE_SLOT_PASS: {prog_res['words_written']:,} words in {elapsed_s:.2f}s, "
                f"blocks_erased={prog_res['blocks_erased']}, Golden/Barrier1 untouched, LM73={pcb_end:.2f}C",
                flush=True,
            )

        if args.restore_dcmd is not None and not (args.multiboot_update or args.multiboot_golden):
            target_dcmd = _parse_int(args.restore_dcmd)
            assert target_dcmd is not None
            rd_res = restore_ep_dcmd_if_supported(tr, target_dcmd)
            report["restore_dcmd"] = rd_res
            if not rd_res["supported"]:
                print(
                    f"RESTORE_DCMD_UNSUPPORTED: cap={rd_res['cap_reg']} target={rd_res['target_dcmd']}",
                    flush=True,
                )
            elif rd_res["ok"]:
                print(
                    f"RESTORE_DCMD_PASS: {rd_res['dcmd_before_restore']} -> {rd_res['dcmd_after']} "
                    f"(status={rd_res['status_reg']})",
                    flush=True,
                )
            else:
                print(
                    f"RESTORE_DCMD_FAIL: target={rd_res['target_dcmd']} got={rd_res['dcmd_after']} "
                    f"status={rd_res['status_reg']} timeout_sticky={rd_res['timeout_sticky']} "
                    f"poll_timed_out={rd_res['poll_timed_out']}",
                    flush=True,
                )
                if args.report is not None:
                    write_text_buffered(args.report, json.dumps(report, indent=2) + "\n")
                    print(f"WROTE_REPORT -> {args.report}", flush=True)
                else:
                    print(json.dumps(report, indent=2), flush=True)
                return 1

        if args.multiboot_update or args.multiboot_golden:
            boot_addr = UPDATE_SLOT_BYTE_ADDR if args.multiboot_update else 0x0000_0000
            magic_before = tr.read32(REG_MAGIC)
            dcmd_before = tr.read32(REG_PCIE_DCMD) & 0xFFFF
            pcb_pre_mb = guard_temp(tr, THERMAL_REDLINE_C)
            print(
                f"Issuing live ICAPE2 MultiBoot -> BPI byte 0x{boot_addr:08X} "
                f"(magic_before=0x{magic_before:08X}, LM73={pcb_pre_mb:.2f}C)...",
                flush=True,
            )
            t_mb = time.monotonic()
            bpi.trigger_multiboot(boot_addr)
            time.sleep(1.0)
            deadline = time.monotonic() + float(args.wait_s)
            last_err: str | None = None
            recovered = False
            magic_after = 0xFFFFFFFF
            while time.monotonic() < deadline:
                try:
                    tr.restore_pci_config_after_multiboot()
                    magic_after = tr.read32(REG_MAGIC)
                    if magic_after == SOC_MAGIC_P8D3:
                        recovered = True
                        break
                except Exception as exc:
                    last_err = str(exc)
                time.sleep(0.25)
            if not recovered:
                raise RuntimeError(
                    f"PCIe link/BAR0 did not recover within {args.wait_s:.1f}s after MultiBoot "
                    f"(last_magic=0x{magic_after:08X}, last_err={last_err})"
                )
            mb_elapsed = round(time.monotonic() - t_mb, 2)
            pcb_post_mb = guard_temp(tr, THERMAL_REDLINE_C)
            sock_magic = tr.read32(S_MAGIC)
            sock_abi = tr.read32(S_ABI_VER)
            sock_vendor = tr.read32(S_VENDOR_ID)
            sock_kid = tr.read32(S_KERNEL_ID)
            dcmd_after_boot = tr.read32(REG_PCIE_DCMD) & 0xFFFF
            dcmd_restore: dict[str, Any] | None = None
            if dcmd_before != 0 and dcmd_after_boot != dcmd_before:
                dcmd_restore = restore_ep_dcmd_if_supported(tr, dcmd_before)
                if dcmd_restore["supported"]:
                    print(
                        f"DCMD_RESTORE: pre=0x{dcmd_before:04X} post_boot=0x{dcmd_after_boot:04X} "
                        f"-> after={dcmd_restore['dcmd_after']} ok={dcmd_restore['ok']} "
                        f"status={dcmd_restore['status_reg']}",
                        flush=True,
                    )
                else:
                    print(
                        f"DCMD_RESTORE_SKIPPED: pre=0x{dcmd_before:04X} post_boot=0x{dcmd_after_boot:04X} "
                        f"(unsupported cap={dcmd_restore['cap_reg']})",
                        flush=True,
                    )
            mb_info = {
                "boot_byte_addr": f"0x{boot_addr:08X}",
                "recovery_s": mb_elapsed,
                "magic_before": f"0x{magic_before:08X}",
                "magic_after": f"0x{magic_after:08X}",
                "ddr3_status": f"0x{tr.read32(REG_DDR3_STATUS):08X}",
                "dma_id": f"0x{tr.read32(REG_DMA_ID):08X}",
                "compute_id": f"0x{tr.read32(REG_COMPUTE_ID):08X}",
                "sock_status": f"0x{tr.read32(REG_SOCK_STATUS):08X}",
                "sock_magic": f"0x{sock_magic:08X}",
                "sock_abi_ver": f"0x{sock_abi:08X}",
                "sock_vendor": f"0x{sock_vendor:08X}",
                "sock_kid": f"0x{sock_kid:08X}",
                "dcmd_before": f"0x{dcmd_before:04X}",
                "dcmd_after_boot": f"0x{dcmd_after_boot:04X}",
                "dcmd_restore": dcmd_restore,
                "lm73_post_c": round(pcb_post_mb, 2),
                "pci_info": tr.get_info(),
            }
            report["multiboot"] = mb_info
            if exp_vendor is not None or exp_kid is not None:
                if sock_magic != EXPECTED_SOCK_MAGIC:
                    raise RuntimeError(
                        f"Post-MultiBoot SOCK_MAGIC=0x{sock_magic:08X} != 0x{EXPECTED_SOCK_MAGIC:08X} "
                        f"(possible fallback to Golden!)"
                    )
            if exp_vendor is not None and sock_vendor != exp_vendor:
                raise RuntimeError(
                    f"Post-MultiBoot SOCK_VENDOR=0x{sock_vendor:08X} != expected 0x{exp_vendor:08X} "
                    f"(possible fallback to Golden!)"
                )
            if exp_kid is not None and sock_kid != exp_kid:
                raise RuntimeError(
                    f"Post-MultiBoot SOCK_KERNEL_ID=0x{sock_kid:08X} != expected 0x{exp_kid:08X} "
                    f"(possible fallback to Golden!)"
                )
            print(
                f"ICAPE2_MULTIBOOT_PASS: recovered in {mb_elapsed:.2f}s, "
                f"SOCK_MAGIC=0x{sock_magic:08X} VENDOR=0x{sock_vendor:08X} KID=0x{sock_kid:08X}, "
                f"LM73={pcb_post_mb:.2f}C",
                flush=True,
            )

    if args.report is not None:
        write_text_buffered(args.report, json.dumps(report, indent=2) + "\n")
        print(f"WROTE_REPORT -> {args.report}", flush=True)
    else:
        print(json.dumps(report, indent=2), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
