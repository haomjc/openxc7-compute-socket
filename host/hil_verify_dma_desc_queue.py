#!/usr/bin/env python3
"""Live Silicon HIL Verification & A/B Benchmark for 32-Entry Hardware DMA Descriptor Queue.

Works across Windows KMDF (win32) and Linux (vfio / sysfs) via host/pcie_transport.py.
Keeps irq_en=0 by default so hosts without an MSI subscriber never receive spurious interrupts;
verifies hardware irq_pending (0x37C bit 31) and W1C clear in polled mode.

Usage:
    python hil_verify_dma_desc_queue.py --backend win32 --device \\\\.\\MyPcieDev --report out.json
    python hil_verify_dma_desc_queue.py --backend vfio  --device 0000:01:00.0 --report out.json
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

# BAR0 CSR offsets
REG_MAGIC = 0x000
REG_DDR3_STATUS = 0x014
REG_PCIE_DCMD = 0x060
REG_LM73_TEMP = 0x070
REG_ECC_CTRL = 0x074
REG_C0_SEC_CNT = 0x084
REG_C1_SEC_CNT = 0x088
REG_C0_DED_CNT = 0x08C
REG_C1_DED_CNT = 0x090

# Legacy DMA CSRs (0x340..0x364)
REG_DMA_CTRL = 0x340
REG_DMA_STATUS = 0x344
REG_DMA_HOST_LO = 0x348
REG_DMA_HOST_HI = 0x34C
REG_DMA_DDR_ADDR = 0x350
REG_DMA_LEN_BYTES = 0x354
REG_DMA_CYCLES = 0x358
REG_DMA_ERR_CNT = 0x35C
REG_DMA_ID = 0x360
REG_COMPUTE_ID = 0x364

# 32-Entry Hardware DMA Descriptor Queue & Optional MSI CSRs (0x368..0x37C)
REG_DMAQ_PUSH = 0x368          # WO: {flags[6:0], 1'b0}
REG_DMAQ_STATUS = 0x36C        # RO: tail[29:24], head[21:16], cnt[13:8], msi_en[5], ovf[4], err_halt[3], full[2], empty[1], busy[0]
REG_DMAQ_CTRL = 0x370          # RW: stop_on_err[3], clr_c[2](WO), abort_clear[1](WO), run_en[0]
REG_DMAQ_COMPLETED = 0x374     # RO
REG_DMAQ_TOTAL_CYCLES = 0x378  # RO
REG_DMAQ_IRQ_CTRL = 0x37C      # RW: irq_pending[31](W1C), msi_sent[23:16](RO), vec[15:8], err[3], each[2], drain[1], en[0]

MAGIC_P8D3 = 0x50384433
DMA_ID_DMA8 = 0x444D4138
DEFAULT_THERMAL_LIMIT_C = 70.0


def encode_push_flags(
    *,
    dir_c2h: int = 0,
    loopback: int = 0,
    ch_sel: int = 0,
    split_cpld: int = 0,
    wire_only: int = 0,
    stream_bypass: int = 0,
) -> int:
    flags = (
        (dir_c2h & 1)
        | ((loopback & 1) << 1)
        | ((ch_sel & 3) << 2)
        | ((split_cpld & 1) << 4)
        | ((wire_only & 1) << 5)
        | ((stream_bypass & 1) << 6)
    )
    return flags << 1


def decode_status(val: int) -> dict[str, int]:
    return {
        "busy": val & 1,
        "empty": (val >> 1) & 1,
        "full": (val >> 2) & 1,
        "err_halt": (val >> 3) & 1,
        "overflow": (val >> 4) & 1,
        "msi_en_sync": (val >> 5) & 1,
        "cnt": (val >> 8) & 0x3F,
        "head": (val >> 16) & 0x3F,
        "tail": (val >> 24) & 0x3F,
    }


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


def clear_ecc_counters(tr: Any) -> None:
    cfg = tr.read32(REG_ECC_CTRL)
    tr.write32(REG_ECC_CTRL, cfg | 0x10)
    tr.write32(REG_ECC_CTRL, cfg & ~0x10)


def read_ecc_counters(tr: Any) -> dict[str, int]:
    return {
        "c0_sec": tr.read32(REG_C0_SEC_CNT),
        "c1_sec": tr.read32(REG_C1_SEC_CNT),
        "c0_ded": tr.read32(REG_C0_DED_CNT),
        "c1_ded": tr.read32(REG_C1_DED_CNT),
    }


def push_desc(
    tr: Any,
    host_phys: int,
    ddr_burst: int,
    n_bytes: int,
    *,
    dir_c2h: int = 0,
    ch_sel: int = 0,
    loopback: int = 0,
    split_cpld: int = 0,
    wire_only: int = 0,
    stream_bypass: int = 0,
) -> None:
    tr.write32(REG_DMA_HOST_LO, host_phys & 0xFFFFFFFF)
    tr.write32(REG_DMA_HOST_HI, (host_phys >> 32) & 0xFFFFFFFF)
    tr.write32(REG_DMA_DDR_ADDR, ddr_burst)
    tr.write32(REG_DMA_LEN_BYTES, n_bytes)
    tr.write32(
        REG_DMAQ_PUSH,
        encode_push_flags(
            dir_c2h=dir_c2h,
            loopback=loopback,
            ch_sel=ch_sel,
            split_cpld=split_cpld,
            wire_only=wire_only,
            stream_bypass=stream_bypass,
        ),
    )


def push_desc_batch(tr: Any, descs: list[tuple[int, int, int, int]]) -> None:
    """Push descriptors via a single bar0_batch call: (host_phys, ddr_burst, n_bytes, push_word)."""
    ops: list[tuple[int, int, int, int]] = []
    for host_phys, ddr_burst, n_bytes, push_word in descs:
        ops.append((SOCK_OP_WRITE32, REG_DMA_HOST_LO, host_phys & 0xFFFFFFFF, 0))
        ops.append((SOCK_OP_WRITE32, REG_DMA_HOST_HI, (host_phys >> 32) & 0xFFFFFFFF, 0))
        ops.append((SOCK_OP_WRITE32, REG_DMA_DDR_ADDR, ddr_burst, 0))
        ops.append((SOCK_OP_WRITE32, REG_DMA_LEN_BYTES, n_bytes, 0))
        ops.append((SOCK_OP_WRITE32, REG_DMAQ_PUSH, push_word, 0))
    tr.bar0_batch(ops)


def wait_queue_drain(tr: Any, label: str, timeout_s: float = 10.0) -> tuple[dict[str, int], int, int]:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        raw = tr.read32(REG_DMAQ_STATUS)
        st = decode_status(raw)
        if st["err_halt"]:
            raise RuntimeError(f"DMAQ {label} halted on error: status=0x{raw:08X} dma_st=0x{tr.read32(REG_DMA_STATUS):08X}")
        if st["empty"] and not st["busy"]:
            return st, tr.read32(REG_DMAQ_COMPLETED), tr.read32(REG_DMAQ_TOTAL_CYCLES)
    raw = tr.read32(REG_DMAQ_STATUS)
    raise TimeoutError(f"DMAQ {label} drain timeout: status=0x{raw:08X} completed={tr.read32(REG_DMAQ_COMPLETED)}")


def wait_legacy_done(tr: Any, label: str, timeout_s: float = 5.0) -> int:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        st = tr.read32(REG_DMA_STATUS)
        if (st & 0x01) == 0 and (st & 0x02):
            if st & 0x0C:
                raise RuntimeError(f"Legacy DMA {label} error: status=0x{st:08X}")
            return tr.read32(REG_DMA_CYCLES)
    raise TimeoutError(f"Legacy DMA {label} timeout: status=0x{tr.read32(REG_DMA_STATUS):08X}")


def run_ab_bench(
    tr: Any,
    *,
    n_ops: int,
    block_bytes: int,
    ddr_base_burst: int,
    label: str,
    use_batch_push: bool = False,
) -> dict[str, Any]:
    guard_temp(tr)
    phys = tr.dma_phys_addr
    total_bytes = n_ops * block_bytes
    src_off = 0x000000
    dst_off = 0x200000
    assert dst_off + total_bytes <= tr.dma_buffer_size, f"DMA buffer too small for {label}"

    # 1. Legacy single-shot BAR0 launch + poll (H2C then C2H)
    t0 = time.perf_counter()
    leg_h2c_cyc = 0
    for i in range(n_ops):
        off = i * block_bytes
        tr.write32(REG_DMA_HOST_LO, (phys + src_off + off) & 0xFFFFFFFF)
        tr.write32(REG_DMA_HOST_HI, ((phys + src_off + off) >> 32) & 0xFFFFFFFF)
        tr.write32(REG_DMA_DDR_ADDR, ddr_base_burst + (off // 64))
        tr.write32(REG_DMA_LEN_BYTES, block_bytes)
        tr.write32(REG_DMA_CTRL, 0x01)  # CH0 H2C
        leg_h2c_cyc += wait_legacy_done(tr, f"leg_h2c_{i}")
    leg_c2h_cyc = 0
    for i in range(n_ops):
        off = i * block_bytes
        tr.write32(REG_DMA_HOST_LO, (phys + dst_off + off) & 0xFFFFFFFF)
        tr.write32(REG_DMA_HOST_HI, ((phys + dst_off + off) >> 32) & 0xFFFFFFFF)
        tr.write32(REG_DMA_DDR_ADDR, ddr_base_burst + (off // 64))
        tr.write32(REG_DMA_LEN_BYTES, block_bytes)
        tr.write32(REG_DMA_CTRL, 0x03)  # CH0 C2H
        leg_c2h_cyc += wait_legacy_done(tr, f"leg_c2h_{i}")
    leg_ms = (time.perf_counter() - t0) * 1000.0

    # 2. Hardware 32-entry descriptor queue (H2C batch then C2H batch)
    tr.write32(REG_DMAQ_CTRL, 0x0E)  # clr_c + abort_clear + stop_on_err
    tr.write32(REG_DMAQ_CTRL, 0x08)  # pause (run_en=0, stop_on_err=1)
    h2c_push = encode_push_flags(dir_c2h=0, ch_sel=0)
    c2h_push = encode_push_flags(dir_c2h=1, ch_sel=0)

    t1 = time.perf_counter()
    if use_batch_push:
        h2c_descs = [
            (phys + src_off + i * block_bytes, ddr_base_burst + (i * block_bytes // 64), block_bytes, h2c_push)
            for i in range(n_ops)
        ]
        push_desc_batch(tr, h2c_descs)
    else:
        for i in range(n_ops):
            off = i * block_bytes
            push_desc(tr, phys + src_off + off, ddr_base_burst + (off // 64), block_bytes, dir_c2h=0, ch_sel=0)
    tr.write32(REG_DMAQ_CTRL, 0x09)  # single BAR0 write launches all n_ops H2C!
    _, done_h, cyc_h = wait_queue_drain(tr, f"{label}_h2c")
    assert done_h == n_ops, f"{label}_h2c expected {n_ops}, got {done_h}"

    tr.write32(REG_DMAQ_CTRL, 0x0C)  # clr_c + stop_on_err + run_en=0
    if use_batch_push:
        c2h_descs = [
            (phys + dst_off + i * block_bytes, ddr_base_burst + (i * block_bytes // 64), block_bytes, c2h_push)
            for i in range(n_ops)
        ]
        push_desc_batch(tr, c2h_descs)
    else:
        for i in range(n_ops):
            off = i * block_bytes
            push_desc(tr, phys + dst_off + off, ddr_base_burst + (off // 64), block_bytes, dir_c2h=1, ch_sel=0)
    tr.write32(REG_DMAQ_CTRL, 0x09)  # single BAR0 write launches all n_ops C2H!
    _, done_c, cyc_c = wait_queue_drain(tr, f"{label}_c2h")
    assert done_c == n_ops, f"{label}_c2h expected {n_ops}, got {done_c}"
    q_ms = (time.perf_counter() - t1) * 1000.0

    # Clear W1C irq_pending
    irq_val = tr.read32(REG_DMAQ_IRQ_CTRL)
    tr.write32(REG_DMAQ_IRQ_CTRL, (irq_val & 0xFFFF) | 0x8000_0000)

    rw_bytes = 2 * total_bytes
    return {
        "label": label,
        "n_ops_each_dir": n_ops,
        "block_bytes": block_bytes,
        "total_bytes_rw": rw_bytes,
        "use_batch_push": use_batch_push,
        "legacy_ms": round(leg_ms, 3),
        "legacy_mbs": round((rw_bytes / 1e6) / (leg_ms / 1000.0), 2),
        "legacy_hw_cycles": leg_h2c_cyc + leg_c2h_cyc,
        "queue_ms": round(q_ms, 3),
        "queue_mbs": round((rw_bytes / 1e6) / (q_ms / 1000.0), 2),
        "queue_hw_cycles": cyc_h + cyc_c,
        "speedup_ratio": round(leg_ms / q_ms, 3) if q_ms > 0 else 0.0,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Live HIL for 32-entry DMA descriptor queue & A/B benchmark")
    parser.add_argument("--backend", choices=("auto", "win32", "vfio", "sysfs"), default="auto")
    parser.add_argument("--device", default=None, help="Win32 device path or Linux PCI BDF")
    parser.add_argument("--report", type=Path, default=THIS_DIR / "hil_dma_desc_queue_report.json")
    args = parser.parse_args(argv)

    report: dict[str, Any] = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "backend": args.backend,
        "irq_en_kept_zero": True,
    }

    with create_pcie_transport(backend=args.backend, device=args.device) as tr:
        t_start = guard_temp(tr)
        magic = tr.read32(REG_MAGIC)
        dma_id = tr.read32(REG_DMA_ID)
        kid = tr.read32(REG_COMPUTE_ID)
        ddr_st = tr.read32(REG_DDR3_STATUS)
        dcmd = tr.read32(REG_PCIE_DCMD)
        live_mps = decode_mps_bytes(dcmd)
        assert magic == MAGIC_P8D3, f"Bad MAGIC 0x{magic:08X}"
        assert dma_id == DMA_ID_DMA8, f"Bad DMA_ID 0x{dma_id:08X}"

        report["device"] = {
            "magic": f"0x{magic:08X}",
            "dma_id": f"0x{dma_id:08X}",
            "compute_id": f"0x{kid:08X}",
            "ddr3_status": f"0x{ddr_st:08X}",
            "pcie_dcmd": f"0x{dcmd:08X}",
            "live_mps_bytes": live_mps,
            "dma_buf_bytes": tr.dma_buffer_size,
            "lm73_start_c": round(t_start, 2),
        }
        print(f"INFO device ok: MAGIC=0x{magic:08X} DMA_ID=0x{dma_id:08X} KID=0x{kid:08X} MPS={live_mps}B T={t_start:.2f}C", flush=True)

        # [1] Reset CSR & telemetry check (keep irq_en=0!)
        tr.write32(REG_DMAQ_CTRL, 0x0E)  # clean reset state + clear counters
        tr.write32(REG_DMAQ_CTRL, 0x09)  # run_en=1, stop_on_err=1
        tr.write32(REG_DMAQ_IRQ_CTRL, 0x8000_000A)  # W1C pending, irq_en=0, drain=1, err=1
        st0_raw = tr.read32(REG_DMAQ_STATUS)
        st0 = decode_status(st0_raw)
        ctrl0 = tr.read32(REG_DMAQ_CTRL)
        comp0 = tr.read32(REG_DMAQ_COMPLETED)
        irq0 = tr.read32(REG_DMAQ_IRQ_CTRL)
        assert st0["empty"] == 1 and st0["busy"] == 0 and st0["cnt"] == 0 and st0["overflow"] == 0 and st0["err_halt"] == 0, st0
        assert ctrl0 == 0x9, f"Expected REG_DMAQ_CTRL=0x9, got 0x{ctrl0:08X}"
        assert comp0 == 0, f"Expected REG_DMAQ_COMPLETED=0, got {comp0}"
        assert (irq0 & 0x0F) == 0x0A and ((irq0 >> 31) & 1) == 0, f"Bad REG_DMAQ_IRQ_CTRL=0x{irq0:08X}"
        report["check1_reset_csrs"] = {"status": f"0x{st0_raw:08X}", "ctrl": f"0x{ctrl0:08X}", "irq": f"0x{irq0:08X}", "msi_en_sync": st0["msi_en_sync"]}
        print(f"PASS [1] Reset CSRs: status=0x{st0_raw:08X} ctrl=0x{ctrl0:08X} irq=0x{irq0:08X} msi_en_sync={st0['msi_en_sync']}", flush=True)

        # [2] 16-descriptor mixed CH0 + CH1 Host<->DDR3 bit-exact batch (single BAR0 launch!)
        guard_temp(tr)
        clear_ecc_counters(tr)
        blk = 128 if live_mps == 128 else 4096
        rng = np.random.default_rng(20261230)
        tx_all = rng.integers(0, 0xFFFFFFFF, size=(8 * blk) // 4, dtype=np.uint32).tobytes()
        tr.write_dma_buffer(tx_all, offset=0x00000)
        tr.write_dma_buffer(bytes(8 * blk), offset=0x10000)

        phys = tr.dma_phys_addr
        tr.write32(REG_DMAQ_CTRL, 0x08)  # pause (run_en=0, stop_on_err=1)
        for i in range(4):  # 4x H2C CH0
            push_desc(tr, phys + i * blk, 0x0200 + (i * blk // 64), blk, dir_c2h=0, ch_sel=0)
        for i in range(4):  # 4x H2C CH1
            push_desc(tr, phys + (4 + i) * blk, 0x0200 + (i * blk // 64), blk, dir_c2h=0, ch_sel=1)
        for i in range(4):  # 4x C2H CH0
            push_desc(tr, phys + 0x10000 + i * blk, 0x0200 + (i * blk // 64), blk, dir_c2h=1, ch_sel=0)
        for i in range(4):  # 4x C2H CH1
            push_desc(tr, phys + 0x10000 + (4 + i) * blk, 0x0200 + (i * blk // 64), blk, dir_c2h=1, ch_sel=1)

        st_pre = decode_status(tr.read32(REG_DMAQ_STATUS))
        assert st_pre["cnt"] == 16, f"Expected cnt=16, got {st_pre}"
        tr.write32(REG_DMAQ_CTRL, 0x09)  # single BAR0 write launches all 16 back-to-back!
        st_post, comp_16, cyc_16 = wait_queue_drain(tr, "mixed_16")
        assert comp_16 == 16 and cyc_16 > 0, f"comp={comp_16} cyc={cyc_16}"

        irq_post = tr.read32(REG_DMAQ_IRQ_CTRL)
        assert ((irq_post >> 31) & 1) == 1, f"Expected irq_pending=1, got 0x{irq_post:08X}"
        tr.write32(REG_DMAQ_IRQ_CTRL, (irq_post & 0xFFFF) | 0x8000_0000)
        irq_clr = tr.read32(REG_DMAQ_IRQ_CTRL)
        assert ((irq_clr >> 31) & 1) == 0, f"W1C irq_pending clear failed: 0x{irq_clr:08X}"

        rx_all = tr.read_dma_buffer(8 * blk, offset=0x10000)
        mism = int(np.count_nonzero(np.frombuffer(rx_all, dtype=np.uint8) != np.frombuffer(tx_all, dtype=np.uint8)))
        ecc = read_ecc_counters(tr)
        assert mism == 0, f"Mixed 16-desc batch mismatch bytes={mism}"
        assert ecc["c0_ded"] == 0 and ecc["c1_ded"] == 0, f"ECC DED error: {ecc}"
        report["check2_mixed_16_ch0_ch1"] = {
            "block_bytes": blk,
            "total_bytes_rw": 16 * blk,
            "completed": comp_16,
            "hw_cycles": cyc_16,
            "mismatches": mism,
            "irq_pending_set_and_w1c": True,
            "ecc": ecc,
        }
        print(f"PASS [2] 16-desc CH0+CH1 batch bit-exact ({8 * blk}B x2, cyc={cyc_16}, ECC DED=0, irq_pending W1C OK)", flush=True)

        # [3] 32-entry full + 33rd overflow sticky + abort_clear & clr_c recovery
        tr.write32(REG_DMAQ_CTRL, 0x08)  # pause
        for i in range(32):
            push_desc(tr, phys, 0x0400 + i, 64, dir_c2h=0, ch_sel=0)
        st_full = decode_status(tr.read32(REG_DMAQ_STATUS))
        assert st_full["full"] == 1 and st_full["cnt"] == 32, f"Expected full@32, got {st_full}"
        push_desc(tr, phys, 0x0400, 64, dir_c2h=0, ch_sel=0)
        st_ovf = decode_status(tr.read32(REG_DMAQ_STATUS))
        assert st_ovf["overflow"] == 1, f"Expected overflow_sticky=1 on 33rd push, got {st_ovf}"
        tr.write32(REG_DMAQ_CTRL, 0x0E)  # clr_c + abort_clear + stop_on_err
        st_rec = decode_status(tr.read32(REG_DMAQ_STATUS))
        comp_rec = tr.read32(REG_DMAQ_COMPLETED)
        assert st_rec["empty"] == 1 and st_rec["overflow"] == 0 and st_rec["err_halt"] == 0 and comp_rec == 0, (st_rec, comp_rec)
        tr.write32(REG_DMAQ_CTRL, 0x09)
        report["check3_full_overflow_abort"] = {"full_cnt": st_full["cnt"], "overflow_set": True, "recovered_empty": True}
        print("PASS [3] 32-entry full, 33rd overflow_sticky, abort_clear+clr_c recovery", flush=True)

        # [4] A/B Benchmarks: 32x back-to-back queue vs legacy single-shot BAR0 polling
        bench_cases = []
        small_blk = 128 if live_mps == 128 else 4096
        large_blk = 128 if live_mps == 128 else 65536
        # Fill source region with deterministic bytes
        max_total = 32 * large_blk
        rng_b = np.random.default_rng(778899)
        tr.write_dma_buffer(rng_b.integers(0, 0xFFFFFFFF, size=max_total // 4, dtype=np.uint32).tobytes(), offset=0x000000)

        for lbl, bsz, batched in (
            (f"32x_{small_blk // 1024 or 0}k_{small_blk}B_write32", small_blk, False),
            (f"32x_{small_blk // 1024 or 0}k_{small_blk}B_bar0batch", small_blk, True),
            (f"32x_{large_blk // 1024 or 0}k_{large_blk}B_write32", large_blk, False),
            (f"32x_{large_blk // 1024 or 0}k_{large_blk}B_bar0batch", large_blk, True),
        ):
            res = run_ab_bench(tr, n_ops=32, block_bytes=bsz, ddr_base_burst=0x1000, label=lbl, use_batch_push=batched)
            # Verify final readback matches source!
            src_chk = tr.read_dma_buffer(32 * bsz, offset=0x000000)
            dst_chk = tr.read_dma_buffer(32 * bsz, offset=0x200000)
            assert src_chk == dst_chk, f"A/B bench data mismatch in {lbl}"
            res["bit_exact"] = True
            bench_cases.append(res)
            print(
                f"BENCH {lbl}: legacy={res['legacy_ms']:.3f}ms ({res['legacy_mbs']:.1f} MB/s) "
                f"vs queue={res['queue_ms']:.3f}ms ({res['queue_mbs']:.1f} MB/s) speedup={res['speedup_ratio']:.2f}x",
                flush=True,
            )

        t_end = guard_temp(tr)
        report["check4_ab_benchmarks"] = bench_cases
        report["lm73_end_c"] = round(t_end, 2)
        report["overall_pass"] = True

    args.report.parent.mkdir(parents=True, exist_ok=True)
    with open(args.report, "w", encoding="utf-8", newline="\n") as f:
        f.write(json.dumps(report, indent=2) + "\n")
    print(f"ALL_DMA_DESC_QUEUE_HIL_CHECKS_PASS -> {args.report}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
