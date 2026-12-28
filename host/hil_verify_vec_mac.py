#!/usr/bin/env python3
"""Standalone Live Silicon HIL Verification for Compute Socket v1 (vec_mac_512_v1, 200.0 MHz).

Uses shared Win32 KMDF PCIe BAR0/DMA transport (pcie_transport.py) targeting \\\\.\\OpenXC7Socket0
(zero external repository imports).
Handles live EP MPS=128B after volatile JTAG SRAM reload automatically by chunking H2C
commands at 128B while keeping C2H single-shot full-size.
NEVER writes BPI Flash.
"""
from __future__ import annotations

from collections.abc import Sequence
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

from pcie_transport import (  # noqa: E402
    DEFAULT_WIN32_DEVICE_PATH,
    Win32PcieBar0DmaTransport,
)

# Shell P8D3 BAR0 CSR offsets (0x000..0x3FF)
REG_MAGIC = 0x000
REG_CAPS = 0x004
REG_STATUS = 0x008
REG_DDR3_STATUS = 0x014
REG_PCIE_LSTAT_CMD = 0x058
REG_PCIE_ALIGN_LC = 0x05C
REG_PCIE_DCMD = 0x060
REG_LM73_TEMP = 0x070
REG_ECC_CTRL = 0x074
REG_C0_SEC_CNT = 0x084
REG_C1_SEC_CNT = 0x088
REG_C0_DED_CNT = 0x08C
REG_C1_DED_CNT = 0x090

# 128-bit Bus-Master DMA CSRs (0x340..0x364)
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

# Compute Socket v1 Supervisor (0x380..0x384)
REG_SOCK_CTRL = 0x380
REG_SOCK_STATUS = 0x384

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
S_BASE_X = SOCK_BASE + 0x040
S_BASE_Y = SOCK_BASE + 0x044
S_BASE_Z = SOCK_BASE + 0x048
S_NBURSTS = SOCK_BASE + 0x04C
S_ALPHA = SOCK_BASE + 0x050
S_BETA = SOCK_BASE + 0x054
S_CFG = SOCK_BASE + 0x058
S_DOT_LO = SOCK_BASE + 0x05C
S_DOT_HI = SOCK_BASE + 0x060

SOC_MAGIC_P8D3 = 0x50384433
DMA_MAGIC_DMA8 = 0x444D4138
EXPECTED_SOCK_MAGIC = 0x534F434B
EXPECTED_ABI_VER = 0x00010000
EXPECTED_VENDOR_ID = 0x4F50454E
EXPECTED_KERNEL_ID = 0x00010100
EXPECTED_CAP_FLAGS = 0x0000001B  # CH0 | CH1 | DSP48 | SELFTEST
EXPECTED_CLK_KHZ = 200_000
EXPECTED_SCRATCH_RST = 0x564D4143  # "VMAC"


def read_lm73_c(tr: Win32PcieBar0DmaTransport) -> float:
    raw = tr.read32(REG_LM73_TEMP) & 0xFFFF
    if raw & 0x8000:
        raw -= 0x10000
    return raw / 128.0


def guard_temp(tr: Win32PcieBar0DmaTransport, limit_c: float = 70.0) -> float:
    t = read_lm73_c(tr)
    if t >= limit_c:
        raise RuntimeError(f"THERMAL REDLINE ABORT: lm73_pcb_c={t:.2f} >= {limit_c:.1f}")
    return t


def wait_dma_done(tr: Win32PcieBar0DmaTransport, label: str, timeout_s: float = 5.0) -> tuple[int, int, int]:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        st = tr.read32(REG_DMA_STATUS)
        if (st & 0x01) == 0 and (st & 0x02):
            return st, tr.read32(REG_DMA_CYCLES), tr.read32(REG_DMA_ERR_CNT)
        time.sleep(0.0001)
    raise TimeoutError(f"DMA {label} timed out: status=0x{tr.read32(REG_DMA_STATUS):08X}")


def clear_ecc_counters(tr: Win32PcieBar0DmaTransport) -> None:
    cfg = tr.read32(REG_ECC_CTRL)
    tr.write32(REG_ECC_CTRL, cfg | 0x10)
    tr.write32(REG_ECC_CTRL, cfg & ~0x10)


def run_dma_cmd(
    tr: Win32PcieBar0DmaTransport, ctrl: int, host_phys: int, ddr_addr: int, n_bytes: int, label: str
) -> tuple[int, int, int]:
    tr.write32(REG_DMA_HOST_LO, host_phys & 0xFFFFFFFF)
    tr.write32(REG_DMA_HOST_HI, (host_phys >> 32) & 0xFFFFFFFF)
    tr.write32(REG_DMA_DDR_ADDR, ddr_addr)
    tr.write32(REG_DMA_LEN_BYTES, n_bytes)
    tr.write32(REG_DMA_CTRL, ctrl)
    return wait_dma_done(tr, label)


def dma_h2c_ch(
    tr: Win32PcieBar0DmaTransport,
    ch: int,
    host_off: int,
    ddr_burst_addr: int,
    n_bytes: int,
    live_mps: int,
    label: str,
) -> tuple[int, int, int]:
    assert ch in (0, 1)
    assert n_bytes > 0 and (n_bytes % 64) == 0
    chunk = min(n_bytes, 128) if live_mps == 128 else n_bytes
    ctrl = 0x01 | (ch << 3)
    h_base = tr.dma_phys_addr + host_off
    st_last = 0
    cyc_tot = 0
    err_tot = 0
    for off in range(0, n_bytes, chunk):
        step = min(chunk, n_bytes - off)
        st_last, cyc, err = run_dma_cmd(tr, ctrl, h_base + off, ddr_burst_addr + (off // 64), step, f"{label}@{off}")
        cyc_tot += cyc
        err_tot += err
    return st_last, cyc_tot, err_tot


def dma_c2h_ch(
    tr: Win32PcieBar0DmaTransport,
    ch: int,
    host_off: int,
    ddr_burst_addr: int,
    n_bytes: int,
    label: str,
) -> tuple[int, int, int]:
    assert ch in (0, 1)
    assert n_bytes > 0 and (n_bytes % 64) == 0
    ctrl = 0x03 | (ch << 3)
    return run_dma_cmd(tr, ctrl, tr.dma_phys_addr + host_off, ddr_burst_addr, n_bytes, label)


def run_ddr3_regression(tr: Win32PcieBar0DmaTransport, n_bytes: int, ddr_addr: int, live_mps: int, seed: int) -> dict:
    guard_temp(tr)
    rng = np.random.default_rng(seed)
    tx_arr = rng.integers(0, 0xFFFFFFFF, size=n_bytes // 4, dtype=np.uint32)
    dst_off = n_bytes
    tr.write_dma_buffer(tx_arr.tobytes(), offset=0)
    tr.write_dma_buffer(bytes(n_bytes), offset=dst_off)
    clear_ecc_counters(tr)

    h_src_base = tr.dma_phys_addr
    h2c_chunk = 128 if live_mps == 128 else n_bytes
    h2c_cyc_total = 0
    h2c_err_total = 0
    h2c_st = 0
    for off in range(0, n_bytes, h2c_chunk):
        st, cyc, err = run_dma_cmd(
            tr, 0x01 | (2 << 3), h_src_base + off, ddr_addr + (off // 128), h2c_chunk, f"DDR3 H2C {n_bytes}@{off}"
        )
        h2c_st = st
        h2c_cyc_total += cyc
        h2c_err_total += err

    h_dst = tr.dma_phys_addr + dst_off
    c2h_st, c2h_cyc, c2h_err = run_dma_cmd(tr, 0x03 | (2 << 3), h_dst, ddr_addr, n_bytes, f"DDR3 C2H {n_bytes}")

    rx_bytes = tr.read_dma_buffer(n_bytes, offset=dst_off)
    mism = int(np.count_nonzero(np.frombuffer(rx_bytes, dtype=np.uint32) != tx_arr))
    c0_sec, c1_sec = tr.read32(REG_C0_SEC_CNT), tr.read32(REG_C1_SEC_CNT)
    c0_ded, c1_ded = tr.read32(REG_C0_DED_CNT), tr.read32(REG_C1_DED_CNT)

    h2c_gbps = (n_bytes / (max(1, h2c_cyc_total) * 8e-9)) / 1e9
    c2h_gbps = (n_bytes / (max(1, c2h_cyc) * 8e-9)) / 1e9
    res = {
        "n_bytes": n_bytes,
        "h2c_chunk_bytes": h2c_chunk,
        "h2c_status": f"0x{h2c_st:08X}",
        "h2c_cycles_125mhz": h2c_cyc_total,
        "h2c_gbps_125mhz_agg": round(h2c_gbps, 3),
        "h2c_err_cnt": h2c_err_total,
        "c2h_status": f"0x{c2h_st:08X}",
        "c2h_cycles_125mhz": c2h_cyc,
        "c2h_gbps_125mhz_single_shot": round(c2h_gbps, 3),
        "c2h_err_cnt": c2h_err,
        "word_mismatches": mism,
        "c0_sec": c0_sec,
        "c1_sec": c1_sec,
        "c0_ded": c0_ded,
        "c1_ded": c1_ded,
    }
    assert mism == 0 and h2c_err_total == 0 and c2h_err == 0 and c0_ded == 0 and c1_ded == 0, f"DDR3 fail: {res}"
    return res


def wait_kernel_done(tr: Win32PcieBar0DmaTransport, label: str, timeout_s: float = 5.0) -> int:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        st = tr.read32(S_STATUS)
        if (st & 0x01) == 0 and (st & 0x02):
            return st
        time.sleep(0.0001)
    raise TimeoutError(f"Kernel {label} timed out: status=0x{tr.read32(S_STATUS):08X}")


def read_dot_i64(tr: Win32PcieBar0DmaTransport) -> int:
    lo = tr.read32(S_DOT_LO) & 0xFFFFFFFF
    hi = tr.read32(S_DOT_HI) & 0xFFFFFFFF
    u64 = (hi << 32) | lo
    return u64 - (1 << 64) if (u64 & (1 << 63)) else u64


def run_vec_mac_case(
    tr: Win32PcieBar0DmaTransport,
    n_bursts: int,
    alpha: int,
    beta: int,
    shift: int,
    z_on_ch1: int,
    live_mps: int,
    seed: int,
) -> dict:
    guard_temp(tr)
    base_x = 0x100000
    base_y = 0x100000
    base_z = 0x180000

    clear_ecc_counters(tr)
    if n_bursts == 0:
        tr.write32(S_BASE_X, base_x)
        tr.write32(S_BASE_Y, base_y)
        tr.write32(S_BASE_Z, base_z)
        tr.write32(S_NBURSTS, 0)
        tr.write32(S_ALPHA, alpha & 0xFFFFFFFF)
        tr.write32(S_BETA, beta & 0xFFFFFFFF)
        tr.write32(S_CFG, (z_on_ch1 & 1) | ((shift & 0xF) << 4))
        tr.write32(S_CTRL, 0x04)  # CLR_DONE
        tr.write32(S_CTRL, 0x01)  # START
        k_st = wait_kernel_done(tr, "nbursts=0")
        dot_got = read_dot_i64(tr)
        k_cyc = tr.read32(S_CYCLE_CNT)
        c0_ded, c1_ded = tr.read32(REG_C0_DED_CNT), tr.read32(REG_C1_DED_CNT)
        res = {
            "n_bursts": 0,
            "n_bytes_per_vec": 0,
            "z_on_ch1": z_on_ch1,
            "alpha": alpha,
            "beta": beta,
            "shift": shift,
            "kernel_status": f"0x{k_st:08X}",
            "kernel_cycles_200m": k_cyc,
            "dot_exp": 0,
            "dot_got": dot_got,
            "lane_mismatches": 0,
            "c0_ded": c0_ded,
            "c1_ded": c1_ded,
        }
        assert (k_st & 0x07) == 0x02 and dot_got == 0 and c0_ded == 0 and c1_ded == 0, f"n_bursts=0 fail: {res}"
        return res

    n_bytes = n_bursts * 64
    n_lanes = n_bursts * 32
    rng = np.random.default_rng(seed)
    x_i16 = rng.integers(-16384, 16384, size=n_lanes, dtype=np.int16)
    y_i16 = rng.integers(-16384, 16384, size=n_lanes, dtype=np.int16)

    s = x_i16.astype(np.int64) * int(alpha) + y_i16.astype(np.int64) * int(beta)
    z_exp = ((s >> int(shift)) & 0xFFFF).astype(np.uint16).view(np.int16)
    dot_exp = int(np.sum(x_i16.astype(np.int64) * y_i16.astype(np.int64)))

    # Reuse host DMA buffer offsets cleanly (supports up to full buffer size per vector)
    assert n_bytes <= tr.dma_buffer_size, f"Vector {n_bytes}B exceeds DMA buffer {tr.dma_buffer_size}B"
    tr.write_dma_buffer(x_i16.tobytes(), offset=0)
    _, h2c_x_cyc, h2c_x_err = dma_h2c_ch(tr, 0, 0, base_x, n_bytes, live_mps, f"VMAC_X_{n_bursts}")
    assert h2c_x_err == 0

    tr.write_dma_buffer(y_i16.tobytes(), offset=0)
    _, h2c_y_cyc, h2c_y_err = dma_h2c_ch(tr, 1, 0, base_y, n_bytes, live_mps, f"VMAC_Y_{n_bursts}")
    assert h2c_y_err == 0

    # Zero output host staging region before launch
    tr.write_dma_buffer(bytes(n_bytes), offset=0)

    # Program and launch vec_mac_512_v1 at 200.0 MHz
    tr.write32(S_BASE_X, base_x)
    tr.write32(S_BASE_Y, base_y)
    tr.write32(S_BASE_Z, base_z)
    tr.write32(S_NBURSTS, n_bursts)
    tr.write32(S_ALPHA, alpha & 0xFFFFFFFF)
    tr.write32(S_BETA, beta & 0xFFFFFFFF)
    tr.write32(S_CFG, (z_on_ch1 & 1) | ((shift & 0xF) << 4))
    tr.write32(S_CTRL, 0x04)  # CLR_DONE
    tr.write32(S_CTRL, 0x01)  # START

    k_st = wait_kernel_done(tr, f"nbursts={n_bursts}")
    k_cyc = tr.read32(S_CYCLE_CNT)
    dot_got = read_dot_i64(tr)

    # Read back Z from target channel
    _, c2h_z_cyc, c2h_z_err = dma_c2h_ch(tr, z_on_ch1 & 1, 0, base_z, n_bytes, f"VMAC_Z_{n_bursts}")
    assert c2h_z_err == 0

    z_bytes = tr.read_dma_buffer(n_bytes, offset=0)
    z_got = np.frombuffer(z_bytes, dtype=np.int16)
    bad_idx = np.nonzero(z_got != z_exp)[0]
    mism = int(bad_idx.size)
    first_bad = None
    if mism > 0:
        i0 = int(bad_idx[0])
        first_bad = {
            "lane_idx": i0,
            "x": int(x_i16[i0]),
            "y": int(y_i16[i0]),
            "exp": int(z_exp[i0]),
            "got": int(z_got[i0]),
        }

    c0_sec, c1_sec = tr.read32(REG_C0_SEC_CNT), tr.read32(REG_C1_SEC_CNT)
    c0_ded, c1_ded = tr.read32(REG_C0_DED_CNT), tr.read32(REG_C1_DED_CNT)

    elapsed_s = max(1, k_cyc) * 5e-9
    eff_bw_gbps = (3.0 * n_bytes) / elapsed_s / 1e9
    eff_gmac_s = (n_bursts * 32.0 * 3.0) / elapsed_s / 1e9

    res = {
        "n_bursts": n_bursts,
        "n_bytes_per_vec": n_bytes,
        "z_on_ch1": z_on_ch1,
        "alpha": alpha,
        "beta": beta,
        "shift": shift,
        "kernel_status": f"0x{k_st:08X}",
        "kernel_cycles_200m": k_cyc,
        "eff_bw_gbps_200m": round(eff_bw_gbps, 3),
        "eff_gmac_s_200m": round(eff_gmac_s, 3),
        "h2c_x_cyc_125m": h2c_x_cyc,
        "h2c_y_cyc_125m": h2c_y_cyc,
        "c2h_z_cyc_125m": c2h_z_cyc,
        "lane_mismatches": mism,
        "first_bad": first_bad,
        "dot_exp": dot_exp,
        "dot_got": dot_got,
        "dot_match": dot_got == dot_exp,
        "c0_sec": c0_sec,
        "c1_sec": c1_sec,
        "c0_ded": c0_ded,
        "c1_ded": c1_ded,
    }
    assert (k_st & 0x07) == 0x02, f"Bad kernel status: {res}"
    assert mism == 0, f"Z lane mismatch: {res}"
    assert dot_got == dot_exp, f"DOT mismatch: {res}"
    assert c0_ded == 0 and c1_ded == 0, f"ECC DED error: {res}"
    return res


def main() -> int:
    out_path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("hil_silicon_report.json")
    report: dict[str, Any] = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "device": DEFAULT_WIN32_DEVICE_PATH,
        "kernel": "vec_mac_512_v1",
        "target_clk_mhz": 200.0,
    }

    with Win32PcieBar0DmaTransport(DEFAULT_WIN32_DEVICE_PATH) as tr:
        # 1a. Restore PCIe BAR0 + BME after volatile JTAG SRAM reload
        deadline = time.monotonic() + 10.0
        magic = 0xFFFFFFFF
        last_err = None
        while time.monotonic() < deadline:
            try:
                tr.restore_pci_config_after_multiboot()
                magic = tr.read32(REG_MAGIC)
                if magic == SOC_MAGIC_P8D3:
                    break
            except Exception as exc:
                last_err = str(exc)
            time.sleep(0.25)
        if magic != SOC_MAGIC_P8D3:
            report["fatal"] = f"BAR0 did not return P8D3 after 10s (last_magic=0x{magic:08X}, last_err={last_err})"
            out_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
            print(json.dumps(report, indent=2))
            return 2

        temp_start = guard_temp(tr)
        dw0 = tr.read32(REG_PCIE_LSTAT_CMD)
        dw1 = tr.read32(REG_PCIE_ALIGN_LC)
        dw2 = tr.read32(REG_PCIE_DCMD)
        lstatus = (dw0 >> 16) & 0xFFFF
        cfg_cmd = dw0 & 0xFFFF
        rxalign = (dw1 >> 16) & 0xFF
        cfg_lcmd = dw1 & 0xFFFF
        cfg_dcmd = dw2 & 0xFFFF
        live_mps = 128 << ((cfg_dcmd >> 5) & 7)
        live_mrrs = 128 << ((cfg_dcmd >> 12) & 7)
        ext_tag = (cfg_dcmd >> 8) & 1

        ddr_st = tr.read32(REG_DDR3_STATUS)
        dma_st = tr.read32(REG_DMA_STATUS)
        sock_st = tr.read32(REG_SOCK_STATUS)
        shell_info = {
            "pci_info": tr.get_info(),
            "magic": f"0x{magic:08X}",
            "caps": f"0x{tr.read32(REG_CAPS):08X}",
            "status": f"0x{tr.read32(REG_STATUS):08X}",
            "ddr3_status": f"0x{ddr_st:08X}",
            "dma_id": f"0x{tr.read32(REG_DMA_ID):08X}",
            "dma_status": f"0x{dma_st:08X}",
            "compute_id": f"0x{tr.read32(REG_COMPUTE_ID):08X}",
            "sock_ctrl": f"0x{tr.read32(REG_SOCK_CTRL):08X}",
            "sock_status": f"0x{sock_st:08X}",
            "pcie_link": {
                "cfg_lstatus_hex": f"0x{lstatus:04X}",
                "cfg_cmd_hex": f"0x{cfg_cmd:04X}",
                "cfg_lcmd_hex": f"0x{cfg_lcmd:04X}",
                "cfg_dcommand_hex": f"0x{cfg_dcmd:04X}",
                "live_mps_bytes": live_mps,
                "live_mrrs_bytes": live_mrrs,
                "live_ext_tag": ext_tag,
                "rxchanisaligned_hex": f"0x{rxalign:02X}",
            },
            "lm73_start_c": round(temp_start, 2),
        }
        report["shell"] = shell_info
        assert tr.read32(REG_DMA_ID) == DMA_MAGIC_DMA8, f"Bad DMA_ID: {shell_info}"
        assert (dma_st & 0x10) != 0, f"BME not live: dma_status=0x{dma_st:08X}"
        print(
            f"PASS Shell/PCIe recovery (lstatus=0x{lstatus:04X} rxalign=0x{rxalign:02X} "
            f"mps={live_mps}B mrrs={live_mrrs}B ddr3=0x{ddr_st:08X} lm73={temp_start:.2f}C)",
            flush=True,
        )

        # 1b. Plane 0 Socket Discovery
        s_magic = tr.read32(S_MAGIC)
        s_abi = tr.read32(S_ABI_VER)
        s_ven = tr.read32(S_VENDOR_ID)
        s_kid = tr.read32(S_KERNEL_ID)
        s_cap = tr.read32(S_CAP_FLAGS)
        s_clk = tr.read32(S_CLK_KHZ)
        s_sc_def = tr.read32(S_SCRATCH)
        sock_disc = {
            "magic": f"0x{s_magic:08X}",
            "abi_ver": f"0x{s_abi:08X}",
            "vendor_id": f"0x{s_ven:08X}",
            "kernel_id": f"0x{s_kid:08X}",
            "cap_flags": f"0x{s_cap:08X}",
            "clk_khz": s_clk,
            "scratch_default": f"0x{s_sc_def:08X}",
        }
        assert s_magic == EXPECTED_SOCK_MAGIC, f"Bad SOCK MAGIC: {sock_disc}"
        assert s_abi == EXPECTED_ABI_VER, f"Bad ABI_VER: {sock_disc}"
        assert s_ven == EXPECTED_VENDOR_ID, f"Bad VENDOR_ID: {sock_disc}"
        assert s_kid == EXPECTED_KERNEL_ID, f"Bad KERNEL_ID: {sock_disc}"
        assert s_cap == EXPECTED_CAP_FLAGS, f"Bad CAP_FLAGS: {sock_disc}"
        assert s_clk == EXPECTED_CLK_KHZ, f"Bad CLK_KHZ: {sock_disc}"
        assert s_sc_def == EXPECTED_SCRATCH_RST, f"Bad SCRATCH default: {sock_disc}"
        tr.write32(S_SCRATCH, 0xA55A1234)
        sc_rw = tr.read32(S_SCRATCH)
        sock_disc["scratch_rw"] = f"0x{sc_rw:08X}"
        assert sc_rw == 0xA55A1234, f"SCRATCH R/W mismatch: 0x{sc_rw:08X}"
        report["socket_discovery"] = sock_disc
        print(f"PASS Plane 0 discovery (kernel_id=0x{s_kid:08X} cap=0x{s_cap:08X} clk={s_clk} kHz)", flush=True)

        # 1c. DDR3-1066 ECC DMA Regression (64 KiB + 1 MiB dual-striped)
        ddr_res = [
            run_ddr3_regression(tr, 65536, 0x010000, live_mps, 1001),
            run_ddr3_regression(tr, 1048576, 0x040000, live_mps, 1002),
        ]
        report["ddr3_regression"] = ddr_res
        print(
            f"PASS DDR3-1066 ECC regression (64K+1M, 1M C2H={ddr_res[1]['c2h_gbps_125mhz_single_shot']} GB/s)",
            flush=True,
        )

        # 1d. Plane 2 Native 512-bit Dual-Channel vec_mac_512_v1 Matrix at 200.0 MHz
        cases = (
            (1, 3, -5, 2, 0, 5001),
            (16, -7, 11, 3, 1, 5002),
            (256, 13, 17, 4, 0, 5003),
            (4096, -19, -23, 5, 1, 5004),
            (16384, 5, -9, 3, 0, 5005),
            (0, 1, 1, 0, 0, 5006),
        )
        mac_results = []
        for nb, al, be, sh, zch, sd in cases:
            r = run_vec_mac_case(tr, nb, al, be, sh, zch, live_mps, sd)
            mac_results.append(r)
            bw = r.get("eff_bw_gbps_200m", 0.0)
            gm = r.get("eff_gmac_s_200m", 0.0)
            print(
                f"  PASS vec_mac n_bursts={nb:5d} z_ch={zch} cyc={r['kernel_cycles_200m']} "
                f"bw={bw:.3f} GB/s gmac/s={gm:.3f} dot=OK",
                flush=True,
            )
        report["vec_mac_matrix"] = mac_results

        # 1e. Supervisor soft_rst Recovery
        tr.write32(S_SCRATCH, 0x13579BDF)
        assert tr.read32(S_SCRATCH) == 0x13579BDF
        tr.write32(REG_SOCK_CTRL, 0x01)
        time.sleep(0.01)
        tr.write32(REG_SOCK_CTRL, 0x00)
        time.sleep(0.01)
        sc_after = tr.read32(S_SCRATCH)
        assert sc_after == EXPECTED_SCRATCH_RST, f"soft_rst did not reset SCRATCH: 0x{sc_after:08X}"
        post_rst = run_vec_mac_case(tr, 256, 11, -13, 2, 1, live_mps, 9999)
        report["soft_rst_recovery"] = {"scratch_after_rst": f"0x{sc_after:08X}", "post_rst_256": post_rst}
        print("PASS Supervisor soft_rst recovery + post-reset 256-burst MAC check", flush=True)

        temp_end = guard_temp(tr)
        report["lm73_end_c"] = round(temp_end, 2)
        report["overall_pass"] = True

    out_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"ALL_VEC_MAC_HIL_CHECKS_PASS -> {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
