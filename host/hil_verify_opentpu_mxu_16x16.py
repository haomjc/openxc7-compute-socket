#!/usr/bin/env python3
"""Live Silicon HIL Verification & GOPS Benchmark for opentpu_mxu_16x16_v1 (256-DSP, 102.4 GOPS @ 200 MHz).

Works across Windows KMDF (win32) and Linux (vfio / sysfs) via host/pcie_transport.py.
Keeps irq_en=0 so hosts without an MSI subscriber never receive spurious interrupts.
"""
from __future__ import annotations

import argparse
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

from pcie_transport import SOCK_OP_WRITE32, create_pcie_transport  # noqa: E402

# Shell BAR0 CSRs
REG_MAGIC = 0x000
REG_PCIE_DCMD = 0x060
REG_LM73_TEMP = 0x070
REG_DMA_CTRL = 0x340
REG_DMA_STATUS = 0x344
REG_DMA_HOST_LO = 0x348
REG_DMA_HOST_HI = 0x34C
REG_DMA_DDR_ADDR = 0x350
REG_DMA_LEN_BYTES = 0x354
REG_DMA_CYCLES = 0x358
REG_DMA_ERR_CNT = 0x35C
REG_DMA_ID = 0x360
REG_DMAQ_PUSH = 0x368
REG_DMAQ_STATUS = 0x36C
REG_DMAQ_CTRL = 0x370
REG_DMAQ_COMPLETED = 0x374
REG_DMAQ_TOTAL_CYCLES = 0x378
REG_DMAQ_IRQ_CTRL = 0x37C
REG_SOCK_CTRL = 0x380
REG_SOCK_STATUS = 0x384

# Single-kernel Compute Socket v1 window (BAR0 0x800..0xFFC)
K_BASE = 0x800
K_MAGIC = K_BASE + 0x000
K_ABI_VER = K_BASE + 0x004
K_VENDOR_ID = K_BASE + 0x008
K_KERNEL_ID = K_BASE + 0x00C
K_CLK_KHZ = K_BASE + 0x014
K_CTRL = K_BASE + 0x018
K_STATUS = K_BASE + 0x01C
K_CYCLE_CNT = K_BASE + 0x020
K_SCRATCH = K_BASE + 0x024
K_MXU_CFG = K_BASE + 0x030
K_BEATS_IN = K_BASE + 0x034
K_BEATS_OUT = K_BASE + 0x038
K_XOR_CSUM = K_BASE + 0x03C
K_W_ADDR = K_BASE + 0x040
K_W_DATA = K_BASE + 0x044
K_W_XOR = K_BASE + 0x048

EXPECT_MAGIC = 0x534F434B
EXPECT_VENDOR = 0x4F545055
EXPECT_KID = 0x00100100
DEFAULT_THERMAL_LIMIT_C = 70.0


def read_lm73_c(tr: Any) -> float:
    raw = tr.read32(REG_LM73_TEMP) & 0xFFFF
    if raw & 0x8000:
        raw -= 0x10000
    return raw / 128.0


def guard_temp(tr: Any, limit_c: float = DEFAULT_THERMAL_LIMIT_C) -> float:
    t = read_lm73_c(tr)
    if t >= limit_c:
        raise RuntimeError(f"THERMAL REDLINE ABORT: lm73_pcb_c={t:.2f} >= {limit_c:.1f}")
    return t


def decode_mps_bytes(dcmd: int) -> int:
    enc = (dcmd >> 5) & 0x7
    return 128 << enc if enc <= 5 else 128


def golden_xor32(data: bytes) -> int:
    arr = np.frombuffer(data, dtype=np.uint32)
    return int(np.bitwise_xor.reduce(arr)) if arr.size else 0


def golden_mxu16(x_i8: np.ndarray, w_i8: np.ndarray, bias_i16: np.ndarray, shift: int, sat: bool, out_i8: bool) -> np.ndarray:
    """Reference 16x16 systolic INT8 matmul.
    x_i8: shape (N, 16) int8
    w_i8: shape (16, 16) int8 indexed [col, k]
    """
    acc = x_i8.astype(np.int32) @ w_i8.T.astype(np.int32)
    shifted = np.right_shift(acc, shift) + bias_i16.astype(np.int32)[None, :]
    if out_i8:
        if sat:
            shifted = np.clip(shifted, -128, 127)
        return shifted.astype(np.int8)
    if sat:
        shifted = np.clip(shifted, -32768, 32767)
    return shifted.astype(np.int16)


def load_weights_16(tr: Any, w_lo: np.ndarray, w_hi: np.ndarray, bias_i16: np.ndarray) -> int:
    words: list[int] = []
    for bank in (w_lo, w_hi):
        for c in range(16):
            raw = bank[c].astype(np.int8).tobytes()
            for kw in range(4):
                words.append(struct.unpack_from("<I", raw, 4 * kw)[0])
    braw = bias_i16.astype(np.int16).tobytes()
    for p in range(8):
        words.append(struct.unpack_from("<I", braw, 4 * p)[0])
    assert len(words) == 136

    ops = [
        (SOCK_OP_WRITE32, K_W_XOR, 0, 0),
        (SOCK_OP_WRITE32, K_W_ADDR, 0, 0),
    ]
    for w in words:
        ops.append((SOCK_OP_WRITE32, K_W_DATA, w, 0))
    tr.bar0_batch(ops)

    exp_xor = 0
    for w in words:
        exp_xor ^= w
    got_xor = tr.read32(K_W_XOR)
    assert got_xor == exp_xor, f"W_XOR mismatch got=0x{got_xor:08X} exp=0x{exp_xor:08X}"
    return got_xor


def wait_dma_done(tr: Any, label: str, timeout_s: float = 5.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        st = tr.read32(REG_DMA_STATUS)
        if (st & 1) == 0 and (st & 2):
            if st & 0x0C:
                raise RuntimeError(f"DMA {label} error status=0x{st:08X}")
            return
    raise TimeoutError(f"DMA {label} timeout status=0x{tr.read32(REG_DMA_STATUS):08X}")


def wait_queue_drain(tr: Any, label: str, timeout_s: float = 10.0) -> int:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        raw = tr.read32(REG_DMAQ_STATUS)
        if (raw >> 3) & 1:
            raise RuntimeError(f"DMAQ {label} err_halt status=0x{raw:08X} dma_st=0x{tr.read32(REG_DMA_STATUS):08X}")
        if ((raw >> 1) & 1) and not (raw & 1):
            return tr.read32(REG_DMAQ_COMPLETED)
    raise TimeoutError(f"DMAQ {label} timeout status=0x{tr.read32(REG_DMAQ_STATUS):08X}")


def stream_roundtrip_chunked(
    tr: Any,
    tx_bytes: bytes,
    live_mps: int,
    *,
    window_bytes: int = 4096,
    use_queue_h2c: bool = False,
) -> tuple[bytes, float]:
    n = len(tx_bytes)
    assert n > 0 and (n % 64) == 0
    phys = tr.dma_phys_addr
    src_off = 0x000000
    dst_off = 0x200000
    assert dst_off + n <= tr.dma_buffer_size
    tr.write_dma_buffer(tx_bytes, offset=src_off)
    tr.write_dma_buffer(bytes(n), offset=dst_off)

    h2c_step = min(window_bytes, 128) if live_mps == 128 else window_bytes
    t0 = time.perf_counter()
    for base in range(0, n, window_bytes):
        win = min(window_bytes, n - base)
        if use_queue_h2c:
            # Push up to 32 stream_bypass H2C chunks + 1 C2H chunk per window
            tr.write32(REG_DMAQ_CTRL, 0x0E)
            tr.write32(REG_DMAQ_CTRL, 0x08)
            ops: list[tuple[int, int, int, int]] = []
            for off in range(0, win, h2c_step):
                ln = min(h2c_step, win - off)
                hp = phys + src_off + base + off
                ops.extend([
                    (SOCK_OP_WRITE32, REG_DMA_HOST_LO, hp & 0xFFFFFFFF, 0),
                    (SOCK_OP_WRITE32, REG_DMA_HOST_HI, (hp >> 32) & 0xFFFFFFFF, 0),
                    (SOCK_OP_WRITE32, REG_DMA_DDR_ADDR, 0, 0),
                    (SOCK_OP_WRITE32, REG_DMA_LEN_BYTES, ln, 0),
                    (SOCK_OP_WRITE32, REG_DMAQ_PUSH, 0x80, 0),  # stream_bypass=1, H2C
                ])
            tr.bar0_batch(ops)
            tr.write32(REG_DMAQ_CTRL, 0x09)
            wait_queue_drain(tr, f"h2c_win@{base}")
            # Single C2H stream_bypass for the window
            hp_dst = phys + dst_off + base
            tr.write32(REG_DMA_HOST_LO, hp_dst & 0xFFFFFFFF)
            tr.write32(REG_DMA_HOST_HI, (hp_dst >> 32) & 0xFFFFFFFF)
            tr.write32(REG_DMA_DDR_ADDR, 0)
            tr.write32(REG_DMA_LEN_BYTES, win)
            tr.write32(REG_DMA_CTRL, 0x83)  # stream_bypass=1, C2H, start=1
            wait_dma_done(tr, f"c2h_win@{base}")
        else:
            for off in range(0, win, h2c_step):
                ln = min(h2c_step, win - off)
                hp = phys + src_off + base + off
                tr.write32(REG_DMA_HOST_LO, hp & 0xFFFFFFFF)
                tr.write32(REG_DMA_HOST_HI, (hp >> 32) & 0xFFFFFFFF)
                tr.write32(REG_DMA_DDR_ADDR, 0)
                tr.write32(REG_DMA_LEN_BYTES, ln)
                tr.write32(REG_DMA_CTRL, 0x81)  # stream_bypass=1, H2C, start=1
                wait_dma_done(tr, f"h2c@{base + off}")
            hp_dst = phys + dst_off + base
            tr.write32(REG_DMA_HOST_LO, hp_dst & 0xFFFFFFFF)
            tr.write32(REG_DMA_HOST_HI, (hp_dst >> 32) & 0xFFFFFFFF)
            tr.write32(REG_DMA_DDR_ADDR, 0)
            tr.write32(REG_DMA_LEN_BYTES, win)
            tr.write32(REG_DMA_CTRL, 0x83)  # stream_bypass=1, C2H, start=1
            wait_dma_done(tr, f"c2h@{base}")
    dt = time.perf_counter() - t0
    return tr.read_dma_buffer(n, offset=dst_off), dt


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Live HIL for opentpu_mxu_16x16_v1 (256 DSP, 102.4 GOPS)")
    ap.add_argument("--backend", choices=("auto", "win32", "vfio", "sysfs"), default="auto")
    ap.add_argument("--device", default=None)
    ap.add_argument("--report", type=Path, default=THIS_DIR / "hil_opentpu_mxu_16x16_report.json")
    args = ap.parse_args(argv)

    report: dict[str, Any] = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "kernel": "opentpu_mxu_16x16_v1",
        "dsp48_count": 256,
        "theoretical_peak_gops_200mhz": 102.4,
        "irq_en_kept_zero": True,
    }

    with create_pcie_transport(backend=args.backend, device=args.device) as tr:
        t0 = guard_temp(tr)
        tr.write32(REG_DMAQ_IRQ_CTRL, 0x8000_000A)  # irq_en=0
        tr.write32(REG_DMAQ_CTRL, 0x0E)
        tr.write32(REG_DMAQ_CTRL, 0x09)

        live_mps = decode_mps_bytes(tr.read32(REG_PCIE_DCMD))
        hdr = [tr.read32(K_MAGIC), tr.read32(K_ABI_VER), tr.read32(K_VENDOR_ID), tr.read32(K_KERNEL_ID), tr.read32(K_CLK_KHZ)]
        assert hdr == [EXPECT_MAGIC, 0x00010000, EXPECT_VENDOR, EXPECT_KID, 200_000], f"Bad header {hdr}"
        assert tr.read32(K_SCRATCH) == EXPECT_VENDOR
        tr.write32(K_SCRATCH, 0x1616CAFE)
        assert tr.read32(K_SCRATCH) == 0x1616CAFE

        rng = np.random.default_rng(20261230)
        w_lo = rng.integers(-32, 33, size=(16, 16), dtype=np.int8)
        w_hi = rng.integers(-32, 33, size=(16, 16), dtype=np.int8)
        bias = rng.integers(-200, 201, size=(16,), dtype=np.int16)
        wxor = load_weights_16(tr, w_lo, w_hi, bias)
        report["check1_header_and_weights"] = {"kid": f"0x{EXPECT_KID:08X}", "w_xor": f"0x{wxor:08X}", "live_mps": live_mps, "lm73_start_c": round(t0, 2)}
        print(f"PASS [1] Header KID=0x{EXPECT_KID:08X}, 136-word dual-bank load W_XOR=0x{wxor:08X}, MPS={live_mps}B, T={t0:.2f}C", flush=True)

        # [2] & [3] Bit-exact Mode 0 (INT16) & Mode 1 (INT8_PACKED)
        cases = [
            ("i16_256b_b0",   256,   False, 0, False, False, 1001),
            ("i16_4k_b1",     4096,  True,  2, True,  False, 1002),
            ("i16_64k_b0",    65536, False, 1, True,  False, 1003),
            ("i8p_256b_b0",   256,   False, 3, True,  True,  2001),
            ("i8p_4k_b1",     4096,  True,  4, True,  True,  2002),
            ("i8p_64k_b0",    65536, False, 3, True,  True,  2003),
        ]
        results = []
        for name, nbytes, bk, sh, sat, out_i8, seed in cases:
            guard_temp(tr)
            crng = np.random.default_rng(seed)
            n_vecs = nbytes // (16 if out_i8 else 32)
            x_mat = crng.integers(-100, 101, size=(n_vecs, 16), dtype=np.int8)
            if out_i8:
                tx_b = x_mat.tobytes()
            else:
                # 16B active vector + 16B zero pad per 32B beat
                tx_pad = np.zeros((n_vecs, 32), dtype=np.int8)
                tx_pad[:, :16] = x_mat
                tx_b = tx_pad.tobytes()
            exp_arr = golden_mxu16(x_mat, w_hi if bk else w_lo, bias, sh, sat, out_i8)
            exp_b = exp_arr.tobytes()

            cfg = (sh & 0xF) | (0x10 if sat else 0) | (0x20 if bk else 0) | (0x40 if out_i8 else 0)
            tr.write32(K_MXU_CFG, cfg)
            tr.write32(K_CTRL, 0x07)

            rx_b, wall_s = stream_roundtrip_chunked(tr, tx_b, live_mps, window_bytes=4096, use_queue_h2c=(live_mps == 128 and nbytes >= 4096))
            mism = int(np.count_nonzero(np.frombuffer(rx_b, dtype=np.uint8) != np.frombuffer(exp_b, dtype=np.uint8)))
            bi = tr.read32(K_BEATS_IN)
            bo = tr.read32(K_BEATS_OUT)
            cyc = tr.read32(K_CYCLE_CNT)
            xg = tr.read32(K_XOR_CSUM)
            xe = golden_xor32(exp_b)
            assert mism == 0 and bi == bo == (nbytes // 32) and xg == xe, f"{name}: mism={mism} beats=({bi},{bo}) xor=0x{xg:08X}/0x{xe:08X}"

            ops_total = n_vecs * 256 * 2
            e2e_gops = (ops_total / wall_s) / 1e9 if wall_s > 0 else 0.0
            hw_gops = (ops_total / (cyc / 200e6)) / 1e9 if cyc > 0 else 0.0
            rec = {
                "name": name, "n_bytes": nbytes, "out_i8": out_i8, "bank": int(bk),
                "vectors": n_vecs, "beats": bo, "hw_cycles": cyc, "wall_ms": round(wall_s * 1000.0, 3),
                "hw_busy_gops": round(hw_gops, 3), "e2e_dma_gops": round(e2e_gops, 4),
                "xor": f"0x{xg:08X}", "mismatches": 0,
            }
            results.append(rec)
            print(f"PASS {name:12s}: {nbytes:6d}B {n_vecs:4d} vecs cyc={cyc:6d} wall={wall_s*1000:7.2f}ms hw={hw_gops:6.2f} GOPS e2e={e2e_gops:6.3f} GOPS", flush=True)
        report["check2_bitexact_and_perf"] = results

        # [4] 16-descriptor dma_desc_queue stream_bypass=1 batch straight through 256-DSP MXU
        guard_temp(tr)
        qblk = 128 if live_mps == 128 else 512
        qvecs = (8 * qblk) // 16  # Mode 1 INT8 packed
        qrng = np.random.default_rng(3003)
        qx = qrng.integers(-64, 65, size=(qvecs, 16), dtype=np.int8)
        qexp = golden_mxu16(qx, w_lo, bias, 3, True, True).tobytes()
        qtx = qx.tobytes()
        tr.write_dma_buffer(qtx, offset=0x000000)
        tr.write_dma_buffer(bytes(len(qtx)), offset=0x200000)
        tr.write32(K_MXU_CFG, 0x53)  # out_i8=1, bank=0, sat=1, shift=3
        tr.write32(K_CTRL, 0x07)
        tr.write32(REG_DMAQ_CTRL, 0x0E)
        tr.write32(REG_DMAQ_CTRL, 0x08)
        phys = tr.dma_phys_addr
        qops: list[tuple[int, int, int, int]] = []
        for i in range(8):
            off = i * qblk
            qops.extend([
                (SOCK_OP_WRITE32, REG_DMA_HOST_LO, (phys + off) & 0xFFFFFFFF, 0),
                (SOCK_OP_WRITE32, REG_DMA_HOST_HI, ((phys + off) >> 32) & 0xFFFFFFFF, 0),
                (SOCK_OP_WRITE32, REG_DMA_DDR_ADDR, 0, 0),
                (SOCK_OP_WRITE32, REG_DMA_LEN_BYTES, qblk, 0),
                (SOCK_OP_WRITE32, REG_DMAQ_PUSH, 0x80, 0),  # stream_bypass H2C
                (SOCK_OP_WRITE32, REG_DMA_HOST_LO, (phys + 0x200000 + off) & 0xFFFFFFFF, 0),
                (SOCK_OP_WRITE32, REG_DMA_HOST_HI, ((phys + 0x200000 + off) >> 32) & 0xFFFFFFFF, 0),
                (SOCK_OP_WRITE32, REG_DMA_DDR_ADDR, 0, 0),
                (SOCK_OP_WRITE32, REG_DMA_LEN_BYTES, qblk, 0),
                (SOCK_OP_WRITE32, REG_DMAQ_PUSH, 0x82, 0),  # stream_bypass C2H
            ])
        tr.bar0_batch(qops)
        tr.write32(REG_DMAQ_CTRL, 0x09)
        qdone = wait_queue_drain(tr, "mxu16_q16")
        assert qdone == 16
        qrx = tr.read_dma_buffer(len(qtx), offset=0x200000)
        assert qrx == qexp, "DMAQ 16-desc stream_bypass MXU16 mismatch"
        tr.write32(REG_DMAQ_IRQ_CTRL, 0x8000_000A)
        report["check3_dmaq_16_stream_bypass"] = {"block_bytes": qblk, "completed": qdone, "bit_exact": True}
        print(f"PASS [3] 16-desc dma_desc_queue stream_bypass=1 through 256-DSP MXU bit-exact (8x{qblk}B)", flush=True)

        # [5] soft_rst recovery
        tr.write32(REG_SOCK_CTRL, 0x01)
        time.sleep(0.01)
        tr.write32(REG_SOCK_CTRL, 0x00)
        time.sleep(0.01)
        assert tr.read32(K_SCRATCH) == EXPECT_VENDOR
        t_end = guard_temp(tr)
        report["check4_soft_rst"] = True
        report["lm73_end_c"] = round(t_end, 2)
        report["overall_pass"] = True
        print(f"PASS [4] soft_rst recovery OK, LM73_end={t_end:.2f}C", flush=True)

    args.report.parent.mkdir(parents=True, exist_ok=True)
    with open(args.report, "w", encoding="utf-8", newline="\n") as f:
        f.write(json.dumps(report, indent=2) + "\n")
    print(f"ALL_OPENTPU_MXU_16X16_HIL_CHECKS_PASS -> {args.report}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
