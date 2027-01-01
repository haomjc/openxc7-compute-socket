#!/usr/bin/env python3
"""Live Silicon HIL & Multi-Outstanding A/B Benchmark for axi4_mo_dma_512_v1 (SV-2023 read_slang).

Works across Windows KMDF (win32) and Linux (vfio / sysfs) via host/pcie_transport.py.
Keeps irq_en=0 so hosts without an MSI subscriber never receive spurious interrupts.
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

from pcie_transport import SOCK_OP_WRITE32, create_pcie_transport  # noqa: E402

# Shell BAR0 CSRs
REG_DDR3_STATUS = 0x014
REG_PCIE_DCMD = 0x060
REG_LM73_TEMP = 0x070
REG_ECC_CTRL = 0x074
REG_C0_SEC_CNT = 0x084
REG_C1_SEC_CNT = 0x088
REG_C0_DED_CNT = 0x08C
REG_C1_DED_CNT = 0x090

REG_DMA_CTRL = 0x340
REG_DMA_STATUS = 0x344
REG_DMA_HOST_LO = 0x348
REG_DMA_HOST_HI = 0x34C
REG_DMA_DDR_ADDR = 0x350
REG_DMA_LEN_BYTES = 0x354
REG_DMAQ_PUSH = 0x368
REG_DMAQ_STATUS = 0x36C
REG_DMAQ_CTRL = 0x370
REG_DMAQ_IRQ_CTRL = 0x37C
REG_SOCK_CTRL = 0x380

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
K_SRC_ADDR = K_BASE + 0x040
K_DST_ADDR = K_BASE + 0x044
K_TOTAL_BURSTS = K_BASE + 0x048
K_CFG = K_BASE + 0x04C
K_XOR_MASK = K_BASE + 0x050
K_XOR_CSUM = K_BASE + 0x054
K_TXN_STATS = K_BASE + 0x058
K_PEAK_INFLIGHT = K_BASE + 0x05C
K_ERR_FLAGS = K_BASE + 0x060

EXPECT_MAGIC = 0x534F434B
EXPECT_VENDOR = 0x4F50454E
EXPECT_KID = 0x00050100
EXPECT_SCRATCH = 0x41584934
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


def read_ecc(tr: Any) -> dict[str, int]:
    return {
        "c0_sec": tr.read32(REG_C0_SEC_CNT),
        "c1_sec": tr.read32(REG_C1_SEC_CNT),
        "c0_ded": tr.read32(REG_C0_DED_CNT),
        "c1_ded": tr.read32(REG_C1_DED_CNT),
    }


def clear_ecc(tr: Any) -> None:
    cfg = tr.read32(REG_ECC_CTRL)
    tr.write32(REG_ECC_CTRL, cfg | 0x10)
    tr.write32(REG_ECC_CTRL, cfg & ~0x10)


def xor32_bytes(data: bytes | np.ndarray, mask: int = 0) -> int:
    arr = data if isinstance(data, np.ndarray) else np.frombuffer(data, dtype=np.uint32)
    val = int(np.bitwise_xor.reduce(arr)) if arr.size else 0
    if mask and (arr.size & 1):
        val ^= mask & 0xFFFFFFFF
    return val & 0xFFFFFFFF


def wait_dma_done(tr: Any, label: str, timeout_s: float = 10.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        st = tr.read32(REG_DMA_STATUS)
        if (st & 1) == 0 and (st & 2):
            if st & 0x0C:
                raise RuntimeError(f"DMA {label} error status=0x{st:08X}")
            return
    raise TimeoutError(f"DMA {label} timeout status=0x{tr.read32(REG_DMA_STATUS):08X}")


def wait_queue_drain(tr: Any, label: str, timeout_s: float = 15.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        raw = tr.read32(REG_DMAQ_STATUS)
        if (raw >> 3) & 1:
            raise RuntimeError(f"DMAQ {label} err_halt status=0x{raw:08X} dma_st=0x{tr.read32(REG_DMA_STATUS):08X}")
        if ((raw >> 1) & 1) and not (raw & 1):
            return
    raise TimeoutError(f"DMAQ {label} timeout status=0x{tr.read32(REG_DMAQ_STATUS):08X}")


def ddr_h2c_upload(tr: Any, payload: bytes, ch: int, ddr_burst: int, live_mps: int) -> None:
    n = len(payload)
    assert n > 0 and (n % 64) == 0 and n <= tr.dma_buffer_size
    tr.write_dma_buffer(payload, offset=0)
    phys = tr.dma_phys_addr
    ch_bits = (ch & 0x3) << 3
    if live_mps == 128:
        # 32-entry dma_desc_queue batches of 128B (4 KiB per batch)
        step = 128
        batch_bytes = 32 * step
        for base in range(0, n, batch_bytes):
            chunk = min(batch_bytes, n - base)
            tr.write32(REG_DMAQ_CTRL, 0x0E)
            tr.write32(REG_DMAQ_CTRL, 0x08)
            ops: list[tuple[int, int, int, int]] = []
            for off in range(0, chunk, step):
                ln = min(step, chunk - off)
                hp = phys + base + off
                da = ddr_burst + ((base + off) // 64)
                ops.extend([
                    (SOCK_OP_WRITE32, REG_DMA_HOST_LO, hp & 0xFFFFFFFF, 0),
                    (SOCK_OP_WRITE32, REG_DMA_HOST_HI, (hp >> 32) & 0xFFFFFFFF, 0),
                    (SOCK_OP_WRITE32, REG_DMA_DDR_ADDR, da, 0),
                    (SOCK_OP_WRITE32, REG_DMA_LEN_BYTES, ln, 0),
                    (SOCK_OP_WRITE32, REG_DMAQ_PUSH, ch_bits, 0),
                ])
            tr.bar0_batch(ops)
            tr.write32(REG_DMAQ_CTRL, 0x09)
            wait_queue_drain(tr, f"h2c_ch{ch}@{base}")
    else:
        tr.write32(REG_DMA_HOST_LO, phys & 0xFFFFFFFF)
        tr.write32(REG_DMA_HOST_HI, (phys >> 32) & 0xFFFFFFFF)
        tr.write32(REG_DMA_DDR_ADDR, ddr_burst)
        tr.write32(REG_DMA_LEN_BYTES, n)
        tr.write32(REG_DMA_CTRL, ch_bits | 0x01)
        wait_dma_done(tr, f"h2c_ch{ch}")


def ddr_c2h_download(tr: Any, n: int, ch: int, ddr_burst: int) -> bytes:
    assert n > 0 and (n % 64) == 0 and n <= tr.dma_buffer_size
    phys = tr.dma_phys_addr
    ch_bits = (ch & 0x3) << 3
    tr.write32(REG_DMA_HOST_LO, phys & 0xFFFFFFFF)
    tr.write32(REG_DMA_HOST_HI, (phys >> 32) & 0xFFFFFFFF)
    tr.write32(REG_DMA_DDR_ADDR, ddr_burst)
    tr.write32(REG_DMA_LEN_BYTES, n)
    tr.write32(REG_DMA_CTRL, ch_bits | 0x03)
    wait_dma_done(tr, f"c2h_ch{ch}")
    return tr.read_dma_buffer(n, offset=0)


def run_engine(
    tr: Any,
    src_burst: int,
    dst_burst: int,
    n_bursts: int,
    axi_len: int,
    max_out: int,
    mode: int,
    xor_en: bool,
    xor_mask: int,
    timeout_s: float = 10.0,
) -> dict[str, int]:
    cfg = (axi_len & 0xFF) | ((max_out & 0x1F) << 8) | ((mode & 0x3) << 13) | ((1 if xor_en else 0) << 15)
    tr.bar0_batch([
        (SOCK_OP_WRITE32, K_SRC_ADDR, src_burst, 0),
        (SOCK_OP_WRITE32, K_DST_ADDR, dst_burst, 0),
        (SOCK_OP_WRITE32, K_TOTAL_BURSTS, n_bursts, 0),
        (SOCK_OP_WRITE32, K_CFG, cfg, 0),
        (SOCK_OP_WRITE32, K_XOR_MASK, xor_mask & 0xFFFFFFFF, 0),
        (SOCK_OP_WRITE32, K_CTRL, 0x05, 0),  # CLR_DONE + START
    ])
    deadline = time.monotonic() + timeout_s
    st = 1
    while time.monotonic() < deadline:
        st = tr.read32(K_STATUS)
        if (st & 1) == 0 and (st & 2):
            break
    else:
        raise TimeoutError(f"Engine timeout mode={mode} mo={max_out} len={axi_len} st=0x{st:08X}")
    cyc = tr.read32(K_CYCLE_CNT)
    csum = tr.read32(K_XOR_CSUM)
    txns = tr.read32(K_TXN_STATS)
    peak = tr.read32(K_PEAK_INFLIGHT)
    errs = tr.read32(K_ERR_FLAGS)
    assert errs == 0 and (st & 4) == 0, f"Engine error st=0x{st:08X} errs=0x{errs:08X}"
    return {
        "cycles": cyc,
        "csum": csum,
        "rd_txns": (txns >> 16) & 0xFFFF,
        "wr_txns": txns & 0xFFFF,
        "peak_c0_rd": peak & 0x1F,
        "peak_c0_wr": (peak >> 5) & 0x1F,
        "peak_c1_rd": (peak >> 10) & 0x1F,
        "peak_c1_wr": (peak >> 15) & 0x1F,
        "err_flags": errs,
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Live HIL & A/B benchmark for axi4_mo_dma_512_v1")
    ap.add_argument("--backend", choices=("auto", "win32", "vfio", "sysfs"), default="auto")
    ap.add_argument("--device", default=None)
    ap.add_argument("--report", type=Path, default=THIS_DIR / "hil_axi4_mo_dma_512_report.json")
    args = ap.parse_args(argv)

    report: dict[str, Any] = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "kernel": "axi4_mo_dma_512_v1",
        "frontend": "yosys read_slang (IEEE 1800-2023)",
        "irq_en_kept_zero": True,
    }

    with create_pcie_transport(backend=args.backend, device=args.device) as tr:
        t0 = guard_temp(tr)
        tr.write32(REG_DMAQ_IRQ_CTRL, 0x8000_000A)  # irq_en=0
        tr.write32(REG_DMAQ_CTRL, 0x0E)
        tr.write32(REG_DMAQ_CTRL, 0x09)
        clear_ecc(tr)

        live_mps = decode_mps_bytes(tr.read32(REG_PCIE_DCMD))
        ddr_st = tr.read32(REG_DDR3_STATUS)
        hdr = [tr.read32(K_MAGIC), tr.read32(K_ABI_VER), tr.read32(K_VENDOR_ID), tr.read32(K_KERNEL_ID), tr.read32(K_CLK_KHZ)]
        assert hdr == [EXPECT_MAGIC, 0x00010000, EXPECT_VENDOR, EXPECT_KID, 200_000], f"Bad header {hdr}"
        assert tr.read32(K_SCRATCH) == EXPECT_SCRATCH
        tr.write32(K_SCRATCH, 0x53563233)
        assert tr.read32(K_SCRATCH) == 0x53563233
        ecc0 = read_ecc(tr)
        assert all(v == 0 for v in ecc0.values()), f"Initial ECC errors: {ecc0}"
        report["check1_header_and_ecc"] = {
            "kid": f"0x{EXPECT_KID:08X}", "ddr3_status": f"0x{ddr_st:08X}", "live_mps": live_mps, "lm73_start_c": round(t0, 2), "ecc": ecc0,
        }
        print(f"PASS [1] Header KID=0x{EXPECT_KID:08X} (SV-2023), DDR3=0x{ddr_st:08X}, MPS={live_mps}B, ECC=0, T={t0:.2f}C", flush=True)

        # Upload 4 MiB deterministic pattern into CH0 @ burst 0
        n_bytes = 4 * 1024 * 1024
        n_bursts = n_bytes // 64
        rng = np.random.default_rng(20261230)
        src_u32 = rng.integers(0, 0x1_0000_0000, size=n_bytes // 4, dtype=np.uint32)
        src_bytes = src_u32.tobytes()
        t_up0 = time.perf_counter()
        ddr_h2c_upload(tr, src_bytes, ch=0, ddr_burst=0, live_mps=live_mps)
        t_up = time.perf_counter() - t_up0
        print(f"INFO Uploaded 4 MiB to CH0 over PCIe DMA in {t_up:.3f}s", flush=True)

        # [2] Mode 0 CH0 -> CH1 copy+XOR A/B benchmark (1 MiB & 4 MiB)
        xor_mask = 0x5A3C_96E1
        ab_results = []
        for label, sz_bytes, axi_len, mo in [
            ("1m_mo1_64b",   1 * 1024 * 1024,  0,  1),
            ("1m_mo1_1kb",   1 * 1024 * 1024, 15,  1),
            ("1m_mo16_1kb",  1 * 1024 * 1024, 15, 16),
            ("4m_mo1_1kb",   4 * 1024 * 1024, 15,  1),
            ("4m_mo16_1kb",  4 * 1024 * 1024, 15, 16),
            ("4m_mo16_4kb",  4 * 1024 * 1024, 63, 16),
        ]:
            guard_temp(tr)
            nb = sz_bytes // 64
            exp_u32 = src_u32[: sz_bytes // 4] ^ np.uint32(xor_mask)
            exp_csum = xor32_bytes(exp_u32)
            res = run_engine(tr, 0, 0, nb, axi_len, mo, mode=0, xor_en=True, xor_mask=xor_mask)
            assert res["csum"] == exp_csum, f"{label} csum mismatch got=0x{res['csum']:08X} exp=0x{exp_csum:08X}"
            rb = ddr_c2h_download(tr, sz_bytes, ch=1, ddr_burst=0)
            assert np.array_equal(np.frombuffer(rb, dtype=np.uint32), exp_u32), f"{label} CH1 data mismatch"
            secs = res["cycles"] / 200e6
            one_way_gbps = (sz_bytes / secs) / 1e9 if secs > 0 else 0.0
            agg_gbps = (2.0 * sz_bytes / secs) / 1e9 if secs > 0 else 0.0
            rec = {
                "name": label, "bytes": sz_bytes, "axi_len": axi_len, "max_out": mo,
                "cycles": res["cycles"], "one_way_gbps": round(one_way_gbps, 3), "agg_gbps": round(agg_gbps, 3),
                "peak_c0_rd": res["peak_c0_rd"], "peak_c1_wr": res["peak_c1_wr"],
                "rd_txns": res["rd_txns"], "wr_txns": res["wr_txns"],
                "csum": f"0x{res['csum']:08X}",
            }
            ab_results.append(rec)
            print(
                f"PASS {label:12s}: cyc={res['cycles']:7d}  1way={one_way_gbps:5.2f} GB/s  agg={agg_gbps:5.2f} GB/s  "
                f"peak(rd={res['peak_c0_rd']:2d},wr={res['peak_c1_wr']:2d})",
                flush=True,
            )
        report["check2_mode0_ab"] = ab_results

        # [3] Mode 1 CH0 -> CH0 copy+XOR (256 KiB -> dst burst 131072 = 8 MiB offset)
        guard_temp(tr)
        m1_bytes = 256 * 1024
        m1_mask = 0xCAFE_1234
        m1_exp = src_u32[: m1_bytes // 4] ^ np.uint32(m1_mask)
        m1_res = run_engine(tr, 0, 131072, m1_bytes // 64, 15, 8, mode=1, xor_en=True, xor_mask=m1_mask)
        assert m1_res["csum"] == xor32_bytes(m1_exp)
        m1_rb = ddr_c2h_download(tr, m1_bytes, ch=0, ddr_burst=131072)
        assert np.array_equal(np.frombuffer(m1_rb, dtype=np.uint32), m1_exp)
        m1_agg = (2.0 * m1_bytes / (m1_res["cycles"] / 200e6)) / 1e9
        report["check3_mode1_ch0_to_ch0"] = {"bytes": m1_bytes, "cycles": m1_res["cycles"], "agg_gbps": round(m1_agg, 3), "peak_rd": m1_res["peak_c0_rd"], "peak_wr": m1_res["peak_c0_wr"]}
        print(f"PASS [3] Mode 1 CH0->CH0 256 KiB bit-exact: cyc={m1_res['cycles']} agg={m1_agg:.2f} GB/s peak(rd={m1_res['peak_c0_rd']},wr={m1_res['peak_c0_wr']})", flush=True)

        # [4] Mode 2 CH0 + CH1 parallel read-checksum (4 MiB + 4 MiB = 8 MiB read)
        guard_temp(tr)
        ch1_u32 = src_u32 ^ np.uint32(xor_mask)  # written in 4m_mo16_4kb above
        exp_par_csum = xor32_bytes(src_u32) ^ xor32_bytes(ch1_u32)
        m2_res = run_engine(tr, 0, 0, n_bursts, 63, 16, mode=2, xor_en=False, xor_mask=0)
        assert m2_res["csum"] == exp_par_csum, f"Mode 2 csum mismatch got=0x{m2_res['csum']:08X} exp=0x{exp_par_csum:08X}"
        m2_agg = (2.0 * n_bytes / (m2_res["cycles"] / 200e6)) / 1e9
        report["check4_mode2_par_rd"] = {"total_bytes": 2 * n_bytes, "cycles": m2_res["cycles"], "agg_read_gbps": round(m2_agg, 3), "peak_c0_rd": m2_res["peak_c0_rd"], "peak_c1_rd": m2_res["peak_c1_rd"]}
        print(f"PASS [4] Mode 2 CH0+CH1 parallel read 8 MiB bit-exact: cyc={m2_res['cycles']} agg={m2_agg:.2f} GB/s peak(c0={m2_res['peak_c0_rd']},c1={m2_res['peak_c1_rd']})", flush=True)

        # [5] ECC check + soft_rst recovery
        ecc_end = read_ecc(tr)
        assert all(v == 0 for v in ecc_end.values()), f"ECC errors after 8 MiB stress: {ecc_end}"
        tr.write32(REG_SOCK_CTRL, 0x01)
        time.sleep(0.01)
        tr.write32(REG_SOCK_CTRL, 0x00)
        time.sleep(0.01)
        assert tr.read32(K_SCRATCH) == EXPECT_SCRATCH
        t_end = guard_temp(tr)
        report["check5_ecc_and_soft_rst"] = {"ecc_end": ecc_end, "soft_rst_ok": True, "lm73_end_c": round(t_end, 2)}
        report["overall_pass"] = True
        print(f"PASS [5] ECC clean (SEC=DED=0), soft_rst OK, LM73_end={t_end:.2f}C", flush=True)

    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8", newline="\n")
    print(f"ALL_AXI4_MO_DMA_512_HIL_CHECKS_PASS -> {args.report}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
