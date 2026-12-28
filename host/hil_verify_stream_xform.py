#!/usr/bin/env python3
"""Live Silicon HIL Verification for Compute Socket v1 (stream_xform_256_v1).

Uses the standalone Win32 KMDF PCIe transport interface in pcie_transport.py
(override device path with OPENXC7_SOCKET_DEVICE environment variable).

Handles live EP MPS=128B after volatile JTAG SRAM reload automatically by
chunking H2C MRd64 commands at 128B while keeping C2H single-shot full-size.
NEVER writes BPI Flash.
"""
from __future__ import annotations

import json
from pathlib import Path
import sys
import time
import numpy as np

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

from pcie_transport import DEFAULT_WIN32_DEVICE_PATH, Win32PcieBar0DmaTransport  # noqa: E402

# Shell P8D3 BAR0 CSR offsets (0x000..0x3FF)
REG_MAGIC          = 0x000
REG_CAPS           = 0x004
REG_STATUS         = 0x008
REG_DDR3_STATUS    = 0x014
REG_PCIE_LSTAT_CMD = 0x058
REG_PCIE_ALIGN_LC  = 0x05C
REG_PCIE_DCMD      = 0x060
REG_LM73_TEMP      = 0x070
REG_ECC_CTRL       = 0x074
REG_C0_SEC_CNT     = 0x084
REG_C1_SEC_CNT     = 0x088
REG_C0_DED_CNT     = 0x08C
REG_C1_DED_CNT     = 0x090

# 128-bit Bus-Master DMA CSRs (0x340..0x364)
REG_DMA_CTRL       = 0x340
REG_DMA_STATUS     = 0x344
REG_DMA_HOST_LO    = 0x348
REG_DMA_HOST_HI    = 0x34C
REG_DMA_DDR_ADDR   = 0x350
REG_DMA_LEN_BYTES  = 0x354
REG_DMA_CYCLES     = 0x358
REG_DMA_ERR_CNT    = 0x35C
REG_DMA_ID         = 0x360
REG_COMPUTE_ID     = 0x364

# Compute Socket v1 Supervisor (0x380..0x384)
REG_SOCK_CTRL      = 0x380
REG_SOCK_STATUS    = 0x384

# Compute Socket v1 Kernel CSR Window (BAR0 0x800..0xFFC -> local 0x000..0x7FC)
SOCK_BASE          = 0x800
S_MAGIC            = SOCK_BASE + 0x000
S_ABI_VER          = SOCK_BASE + 0x004
S_VENDOR_ID        = SOCK_BASE + 0x008
S_KERNEL_ID        = SOCK_BASE + 0x00C
S_CAP_FLAGS        = SOCK_BASE + 0x010
S_CLK_KHZ          = SOCK_BASE + 0x014
S_CTRL             = SOCK_BASE + 0x018
S_STATUS           = SOCK_BASE + 0x01C
S_CYCLE_CNT        = SOCK_BASE + 0x020
S_SCRATCH          = SOCK_BASE + 0x024
S_SCALE            = SOCK_BASE + 0x040
S_BIAS             = SOCK_BASE + 0x044
S_SHIFT_CFG        = SOCK_BASE + 0x048
S_BEATS_IN         = SOCK_BASE + 0x04C
S_BEATS_OUT        = SOCK_BASE + 0x050
S_PKTS_OUT         = SOCK_BASE + 0x054
S_XOR_CSUM         = SOCK_BASE + 0x058

SOC_MAGIC_P8D3     = 0x50384433
DMA_MAGIC_DMA8     = 0x444D4138
EXPECTED_SOCK_MAGIC = 0x534F434B
EXPECTED_ABI_VER    = 0x00010000
EXPECTED_VENDOR_ID  = 0x4F50454E
EXPECTED_KERNEL_ID  = 0x00030100
EXPECTED_CAP_FLAGS  = 0x0000000C  # SOCK_CAP_AXIS256 | SOCK_CAP_DSP48
EXPECTED_CLK_KHZ    = 200_000
EXPECTED_SCRATCH_RST = 0x5354524D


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


def run_dma_cmd(tr: Win32PcieBar0DmaTransport, ctrl: int, host_phys: int, ddr_addr: int, n_bytes: int, label: str) -> tuple[int, int, int]:
    tr.write32(REG_DMA_HOST_LO, host_phys & 0xFFFFFFFF)
    tr.write32(REG_DMA_HOST_HI, (host_phys >> 32) & 0xFFFFFFFF)
    tr.write32(REG_DMA_DDR_ADDR, ddr_addr)
    tr.write32(REG_DMA_LEN_BYTES, n_bytes)
    tr.write32(REG_DMA_CTRL, ctrl)
    return wait_dma_done(tr, label)


def golden_transform(inp: np.ndarray, scale: int, bias: int, shift: int, bypass_raw: bool) -> np.ndarray:
    if bypass_raw:
        return inp.astype(np.int16, copy=True)
    p = (inp.astype(np.int64) * int(scale)) >> int(shift)
    out = (p + int(bias)) & 0xFFFF
    return out.astype(np.uint16).view(np.int16)


def golden_xor32(data_bytes: bytes) -> int:
    u32 = np.frombuffer(data_bytes, dtype=np.uint32)
    return int(np.bitwise_xor.reduce(u32))


def run_ddr3_regression(tr: Win32PcieBar0DmaTransport, n_bytes: int, ddr_addr: int, live_mps: int, seed: int) -> dict:
    guard_temp(tr)
    rng = np.random.default_rng(seed)
    tx_arr = rng.integers(0, 0xFFFFFFFF, size=n_bytes // 4, dtype=np.uint32)
    dst_off = n_bytes
    tr.write_dma_buffer(tx_arr.tobytes(), offset=0)
    tr.write_dma_buffer(bytes(n_bytes), offset=dst_off)
    clear_ecc_counters(tr)

    # H2C dual-striped (ch_sel=2); chunk at 128B if live EP MPS=128B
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

    # C2H dual-striped (ch_sel=2): always single-shot full size!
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
        "c0_sec": c0_sec, "c1_sec": c1_sec,
        "c0_ded": c0_ded, "c1_ded": c1_ded,
    }
    assert mism == 0 and h2c_err_total == 0 and c2h_err == 0 and c0_ded == 0 and c1_ded == 0, f"DDR3 regression fail: {res}"
    return res


def run_stream_case(
    tr: Win32PcieBar0DmaTransport,
    n_bytes: int,
    scale: int,
    bias: int,
    shift: int,
    bypass_raw: bool,
    live_mps: int,
    seed: int,
) -> dict:
    assert 0 < n_bytes <= 12288 and (n_bytes % 128) == 0, f"Unsafe stream burst size {n_bytes}"
    guard_temp(tr)

    rng = np.random.default_rng(seed)
    inp = rng.integers(-16384, 16384, size=n_bytes // 2, dtype=np.int16)
    exp = golden_transform(inp, scale, bias, shift, bypass_raw)
    exp_bytes = exp.tobytes()
    exp_xor = golden_xor32(exp_bytes)

    dst_off = n_bytes
    tr.write_dma_buffer(inp.tobytes(), offset=0)
    tr.write_dma_buffer(bytes(n_bytes), offset=dst_off)

    shift_cfg = (shift & 0xF) | (0x10 if bypass_raw else 0x00)
    tr.write32(S_SCALE, scale & 0xFFFFFFFF)
    tr.write32(S_BIAS, bias & 0xFFFFFFFF)
    tr.write32(S_SHIFT_CFG, shift_cfg)
    tr.write32(S_CTRL, 0x07)  # STREAM_EN | CLR_STATS | CLR_DONE

    # H2C Stream Bypass: chunk at 128B if live EP MPS=128B
    h_src_base = tr.dma_phys_addr
    h2c_chunk = 128 if live_mps == 128 else n_bytes
    h2c_cyc_total = 0
    h2c_err_total = 0
    h2c_st = 0
    for off in range(0, n_bytes, h2c_chunk):
        st, cyc, err = run_dma_cmd(tr, 0x81, h_src_base + off, 0, h2c_chunk, f"STREAM H2C {n_bytes}@{off}")
        h2c_st = st
        h2c_cyc_total += cyc
        h2c_err_total += err

    # C2H Stream Bypass: always single-shot full size!
    h_dst = tr.dma_phys_addr + dst_off
    c2h_st, c2h_cyc, c2h_err = run_dma_cmd(tr, 0x83, h_dst, 0, n_bytes, f"STREAM C2H {n_bytes}")

    rx_bytes = tr.read_dma_buffer(n_bytes, offset=dst_off)
    rx = np.frombuffer(rx_bytes, dtype=np.int16)
    bad_idx = np.nonzero(rx != exp)[0]
    mism = int(bad_idx.size)
    first_bad = None
    if mism > 0:
        i0 = int(bad_idx[0])
        first_bad = {"lane_idx": i0, "in": int(inp[i0]), "exp": int(exp[i0]), "got": int(rx[i0])}

    beats_in = tr.read32(S_BEATS_IN)
    beats_out = tr.read32(S_BEATS_OUT)
    pkts_out = tr.read32(S_PKTS_OUT)
    xor_got = tr.read32(S_XOR_CSUM)
    k_cycles = tr.read32(S_CYCLE_CNT)
    k_status = tr.read32(S_STATUS)
    exp_beats = n_bytes // 32
    exp_pkts = n_bytes // h2c_chunk

    res = {
        "n_bytes": n_bytes,
        "h2c_chunk_bytes": h2c_chunk,
        "scale": scale, "bias": bias, "shift": shift, "bypass_raw": bypass_raw,
        "h2c_status": f"0x{h2c_st:08X}", "h2c_cyc_125m": h2c_cyc_total, "h2c_err": h2c_err_total,
        "c2h_status": f"0x{c2h_st:08X}", "c2h_cyc_125m": c2h_cyc, "c2h_err": c2h_err,
        "lane_mismatches": mism, "first_bad": first_bad,
        "beats_in": beats_in, "beats_out": beats_out, "pkts_out": pkts_out, "pkts_exp": exp_pkts,
        "xor_exp": f"0x{exp_xor:08X}", "xor_got": f"0x{xor_got:08X}",
        "kernel_cycles_200m": k_cycles, "kernel_status": f"0x{k_status:08X}",
    }
    assert mism == 0, f"STREAM DATA MISMATCH: {res}"
    assert h2c_err_total == 0 and c2h_err == 0, f"STREAM DMA ERROR: {res}"
    assert beats_in == exp_beats and beats_out == exp_beats, f"BEAT COUNT MISMATCH: {res}"
    assert pkts_out == exp_pkts, f"PKTS_OUT mismatch: {res}"
    assert xor_got == exp_xor, f"XOR MISMATCH: {res}"
    assert k_cycles > 0, f"CYCLE_CNT == 0: {res}"
    return res


def run_loopback_multitag_stream(tr: Win32PcieBar0DmaTransport, n_bytes: int, scale: int, bias: int, shift: int, seed: int) -> dict:
    """Exercise 16-tag 256B split-CplD reorder buffer + AXIS-256 stream bypass via internal loopback BRAM."""
    assert n_bytes in (1024, 4096)
    guard_temp(tr)
    rng = np.random.default_rng(seed)
    inp = rng.integers(-16384, 16384, size=n_bytes // 2, dtype=np.int16)
    exp = golden_transform(inp, scale, bias, shift, False)
    exp_xor = golden_xor32(exp.tobytes())

    # Stage input into DDR3 via 128B-safe H2C, then C2H lb=1 -> internal 8 KiB BRAM @ 0x0000
    # Wait: use C2H from DDR3 -> lb=1 BRAM, then H2C lb=1 split_cpld=1 -> AXIS-256 -> kernel!
    # First put payload into DDR3 via normal real H2C (128B chunks if MPS=128)
    tr.write_dma_buffer(inp.tobytes(), offset=0)
    tr.write_dma_buffer(bytes(n_bytes), offset=n_bytes)
    for off in range(0, n_bytes, 128):
        run_dma_cmd(tr, 0x01 | (2 << 3), tr.dma_phys_addr + off, 0x020000 + (off // 128), 128, f"LB_STAGE_H2C@{off}")
    # DDR3 -> Internal loopback BRAM 0x0000 (C2H, lb=1)
    run_dma_cmd(tr, 0x03 | 0x04 | (2 << 3), 0x0000, 0x020000, n_bytes, f"LB_LOAD_C2H_{n_bytes}")

    # Configure kernel
    tr.write32(S_SCALE, scale & 0xFFFFFFFF)
    tr.write32(S_BIAS, bias & 0xFFFFFFFF)
    tr.write32(S_SHIFT_CFG, shift & 0xF)
    tr.write32(S_CTRL, 0x07)

    # Multi-tag 256B split-CplD H2C loopback -> AXIS-256 -> kernel (CTRL = start|lb|split_cpld|stream_bypass = 0xC5)
    # Check bit positions in joint_soc_csr.v: [0]=start, [1]=dir, [2]=lb, [4:3]=ch_sel, [5]=split_cpld, [6]=wire_only, [7]=stream_bypass
    h_st, h_cyc, h_err = run_dma_cmd(tr, 0x01 | 0x04 | 0x20 | 0x80, 0x0000, 0, n_bytes, f"LB_MT_H2C_{n_bytes}")
    # C2H stream bypass -> Host RAM directly (single-shot)
    c_st, c_cyc, c_err = run_dma_cmd(tr, 0x83, tr.dma_phys_addr + n_bytes, 0, n_bytes, f"LB_MT_C2H_{n_bytes}")

    rx = np.frombuffer(tr.read_dma_buffer(n_bytes, offset=n_bytes), dtype=np.int16)
    mism = int(np.count_nonzero(rx != exp))
    beats_in = tr.read32(S_BEATS_IN)
    beats_out = tr.read32(S_BEATS_OUT)
    pkts_out = tr.read32(S_PKTS_OUT)
    xor_got = tr.read32(S_XOR_CSUM)
    res = {
        "n_bytes": n_bytes,
        "h2c_lb_status": f"0x{h_st:08X}", "h2c_lb_cyc_125m": h_cyc, "h2c_lb_err": h_err,
        "c2h_status": f"0x{c_st:08X}", "c2h_cyc_125m": c_cyc, "c2h_err": c_err,
        "lane_mismatches": mism,
        "beats_in": beats_in, "beats_out": beats_out, "pkts_out": pkts_out,
        "xor_exp": f"0x{exp_xor:08X}", "xor_got": f"0x{xor_got:08X}",
    }
    assert mism == 0 and h_err == 0 and c_err == 0, f"LB_MT fail: {res}"
    assert beats_in == n_bytes // 32 and beats_out == n_bytes // 32 and pkts_out == 1 and xor_got == exp_xor, f"LB_MT meta fail: {res}"
    return res


def main() -> int:
    out_path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("hil_silicon_report.json")
    report: dict = {"timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "device": DEFAULT_WIN32_DEVICE_PATH}

    with Win32PcieBar0DmaTransport(DEFAULT_WIN32_DEVICE_PATH) as tr:
        # 1. Restore PCIe BAR0 + BME after volatile JTAG SRAM reload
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
        # 2. Shell / PCIe / DDR3-1066 health + live MPS/MRRS telemetry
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

        # 3. Plane 0 Compute Socket v1 discovery
        sock_disc = {
            "magic": f"0x{tr.read32(S_MAGIC):08X}",
            "abi_ver": f"0x{tr.read32(S_ABI_VER):08X}",
            "vendor_id": f"0x{tr.read32(S_VENDOR_ID):08X}",
            "kernel_id": f"0x{tr.read32(S_KERNEL_ID):08X}",
            "cap_flags": f"0x{tr.read32(S_CAP_FLAGS):08X}",
            "clk_khz": tr.read32(S_CLK_KHZ),
            "scratch_default": f"0x{tr.read32(S_SCRATCH):08X}",
        }
        assert tr.read32(S_MAGIC) == EXPECTED_SOCK_MAGIC, f"Bad SOCK MAGIC: {sock_disc}"
        assert tr.read32(S_ABI_VER) == EXPECTED_ABI_VER, f"Bad ABI_VER: {sock_disc}"
        assert tr.read32(S_VENDOR_ID) == EXPECTED_VENDOR_ID, f"Bad VENDOR_ID: {sock_disc}"
        assert tr.read32(S_KERNEL_ID) == EXPECTED_KERNEL_ID, f"Bad KERNEL_ID: {sock_disc}"
        assert tr.read32(S_CAP_FLAGS) == EXPECTED_CAP_FLAGS, f"Bad CAP_FLAGS: {sock_disc}"
        assert tr.read32(S_CLK_KHZ) == EXPECTED_CLK_KHZ, f"Bad CLK_KHZ: {sock_disc}"
        # Allow rerun when scratch was modified prior? No, freshly loaded gives default 0x5354524D
        tr.write32(S_SCRATCH, 0xA55A1234)
        sc_rw = tr.read32(S_SCRATCH)
        sock_disc["scratch_rw"] = f"0x{sc_rw:08X}"
        assert sc_rw == 0xA55A1234, f"SCRATCH R/W mismatch: 0x{sc_rw:08X}"
        report["socket_discovery"] = sock_disc
        print(f"PASS Plane 0 discovery (live_mps={live_mps}B live_mrrs={live_mrrs}B lstatus=0x{lstatus:04X})", flush=True)

        # 4. Internal Loopback multi-tag 256B split-CplD + AXIS-256 stream bypass (1024B, 4096B)
        lb_res = [
            run_loopback_multitag_stream(tr, 1024, 5, 19, 2, 4001),
            run_loopback_multitag_stream(tr, 4096, -7, -123, 3, 4002),
        ]
        report["loopback_multitag_stream"] = lb_res
        print("PASS Multi-tag 256B split-CplD loopback + AXIS-256 (1024B, 4096B)", flush=True)

        # 5. Plane 3 AXIS-256 Stream-Bypass real-hardware compute sweep (18 cases)
        sizes = (128, 256, 1024, 4096, 8192, 12288)
        transforms = (
            ("affine_pos", 5, 19, 2, False),
            ("affine_neg", -7, -123, 3, False),
            ("bypass_raw", 1, 0, 0, True),
        )
        stream_results = []
        for idx_t, (tname, sc, bi, sh, byp) in enumerate(transforms):
            for idx_s, sz in enumerate(sizes):
                r = run_stream_case(tr, sz, sc, bi, sh, byp, live_mps, 2000 + idx_t * 100 + idx_s)
                r["transform"] = tname
                stream_results.append(r)
        report["stream_bypass_sweep"] = stream_results
        print(f"PASS Plane 3 AXIS-256 real-PCIe sweep ({len(stream_results)} cases, 0 mismatches)", flush=True)

        # 6. DDR3-1066 ECC DMA regression (64 KiB + 1 MiB dual-striped)
        ddr_res = [
            run_ddr3_regression(tr, 65536, 0x010000, live_mps, 1001),
            run_ddr3_regression(tr, 1048576, 0x040000, live_mps, 1002),
        ]
        report["ddr3_regression"] = ddr_res
        print(f"PASS DDR3-1066 ECC regression (64K+1M, 1M C2H={ddr_res[1]['c2h_gbps_125mhz_single_shot']} GB/s)", flush=True)

        # 7. Supervisor soft_rst recovery test
        tr.write32(S_SCRATCH, 0x13579BDF)
        assert tr.read32(S_SCRATCH) == 0x13579BDF
        tr.write32(REG_SOCK_CTRL, 0x01)
        time.sleep(0.01)
        tr.write32(REG_SOCK_CTRL, 0x00)
        time.sleep(0.01)
        sc_after = tr.read32(S_SCRATCH)
        assert sc_after == EXPECTED_SCRATCH_RST, f"soft_rst did not reset SCRATCH: 0x{sc_after:08X}"
        post_rst = run_stream_case(tr, 4096, 11, -37, 1, False, live_mps, 9999)
        report["soft_rst_recovery"] = {"scratch_after_rst": f"0x{sc_after:08X}", "post_rst_4k": post_rst}
        print("PASS Supervisor soft_rst recovery + post-reset 4 KiB stream transform", flush=True)

        temp_end = guard_temp(tr)
        report["lm73_end_c"] = round(temp_end, 2)
        report["overall_pass"] = True

    out_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"ALL_HIL_CHECKS_PASS -> {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
