# OpenXC7 Compute Socket

Open-source **4-plane compute socket contract (v1)** and **multi-kernel concurrent fabric (v2)** for Xilinx 7-series FPGAs built with the pure open-source **OpenXC7** toolchain (`Yosys` + `nextpnr-himbaechel` + `prjxray`).

> **Self-contained & permissively licensed**: All original RTL, composers, testbenches, and host utilities are **MIT-licensed**. Bundled `openTPU` DSP primitives are **Apache-2.0**. Non-MIT/Apache external IP (`pcie_7x`, `UberDDR3`) is **not** committed here and is fetched on demand via `third_party/fetch_external_ip.sh`. See [`THIRD_PARTY_LICENSES.md`](THIRD_PARTY_LICENSES.md).

## Architecture Overview

- **[`contract/`](contract/README.md) — Compute Socket v1 (4-Plane Plug-and-Play Contract)**:
  1. **Control Plane**: 4-phase toggle CDC (`sys_clk` ↔ `comp_clk`) with 1024-cycle anti-hang watchdog (`0xDEAD_50C0` timeout, `0xDEAD_50C1` in-reset).
  2. **Memory Plane**: Native 512-bit DDR3 burst ports (CH0 / CH1) with Block-RAM async CDC (`0` `RAM32M`, `0` `SRL`) and transparent Hsiao `(72, 64)` SECDED ECC.
  3. **Stream Bypass Plane (`AXIS-256`)**: Direct `128-bit PCIe DMA ↔ 256-bit AXIS` kernel bypass (`0` LUTs/BRAMs when disabled).
  4. **Clock / Reset Plane**: Isolated `comp_clk` domain with quiescent drain gating on soft reset.
- **[`socket_v2/`](socket_v2/README.md) — Compute Socket v2 (Multi-Kernel Concurrent Fabric)**:
  - Packs multiple unmodified v1 kernels into **one single bitstream** with BAR0 `0x800..0xFFF` 256 B slot slicing, per-slot reset (`SLOT_RST_MASK`), round-robin 512-bit memory arbitration (`socket_v2_mem_arb.v`), and packet-boundary-safe 256-bit AXIS switching / 2-stage chaining (`socket_v2_axis_xbar.v`).
- **[`shell_v5/`](shell_v5/)** — Reference Shell glue RTL: `128-bit` bus-master DMA (`pcie_7s_bm_dma_128.v`), Option-A `250 MHz` BAR0 completer, Hsiao `(72, 64)` ECC subsystem, pure-PCIe BPI x16 NOR flash writer (`bpi_nor_writer.v`), `ICAPE2` IPROG MultiBoot controller (`icap_multiboot.v`), LM73 I²C poller, PCIe SMBus controller, differential clock frequency meter, and `BSCANE2` JTAG bridge.
- **[`kernels/`](kernels/)** — Reference kernels & manifests:
  - `anchor_v1` (minimal health anchor, MIT)
  - `axi4_shim_demo_v1` (AXI4-128 ↔ Native-512 adapter demo, MIT)
  - `vec_mac_512_v1` (dual-channel 512-bit DDR3 vector MAC, 48 `DSP48E1`, MIT)
  - `stream_xform_256_v1` (16× `int16` affine `AXIS-256` pipeline, 16 `DSP48E1`, MIT)
  - `opentpu_mxu_v1` (4×8 systolic `INT8` MXU adapted from [`FeSens/openTPU`](https://github.com/FeSens/openTPU), 32 `DSP48E1`, Apache-2.0)
  - `axi4_mo_dma_512_v1` (SystemVerilog-2023 `read_slang` dual-channel multi-outstanding AXI4-512 streaming DMA engine over reusable `contract/axi4_512_mo_bridge.v`, MIT)
  - `combo_3k_v2` (concurrent 3-kernel Socket v2 reference combo: `vec_mac_512_v1` + `stream_xform_256_v1` + `opentpu_mxu_v1`)
- **[`host/`](host/README.md)** — Vendor-neutral Win32 BAR0/DMA transport interface, pure-PCIe BPI flash + MultiBoot tool, and live-silicon HIL verification scripts.

## Verified Live Silicon Results (`YPCB-00338-1P1` / `XC7K480T-2`)

Tested on **`combo_3k_v2`** (3 concurrent kernels, `96 DSP48E1`, `95 RAMB36E1`, `8 RAMB18E1`, `0 SRL`) built end-to-end with OpenXC7 (`nextpnr-himbaechel` + `prjxray`):

| Metric | Measured Result |
| --- | --- |
| Physical clock closure (`nextpnr-himbaechel`) | **9 / 9 clocks PASS** (`clk200_0_bufg=201.25 MHz`, `user_clk_out=256.61 MHz`, `dma_clk_125m=135.28 MHz`, `controller_clk=114.22 MHz`) |
| Pure-PCIe Update-Slot (`0x0180_0000`) flash | **221.36 s** (Golden Slot & XAPP1247 Barrier 1 untouched, CRC32C verified) |
| Zero-JTAG `ICAPE2` MultiBoot relink | **3.51 s** (PCIe Gen2 x8 restored, `KID=0x0002FFFF`) |
| 1 MiB C2H DMA throughput | **3.197 GB/s** |
| Dual-channel DDR3-1066 ECC errors | **0 SEC / 0 DED** across 6-in-1 concurrent stress (`LM73 = 42.5 °C`) |
| Compute output verification | **0 mismatches** across all 3 co-resident kernels |

### `axi4_mo_dma_512_v1` (SV-2023 `read_slang`, `KERNEL_ID=0x00050100`)

Multi-outstanding AXI4-512 dual-channel benchmark (`axi_len=15`, `clk=200 MHz`, `mps=128 B`, `88 RAMB36E1`, `8 RAMB18E1`, `0 DSP48E1`, `0 SRL`):

| Metric | Measured Result |
| --- | --- |
| Physical clock closure (`nextpnr-himbaechel`) | **All Stage 2 gates PASS** (`clk200_0_bufg=205.63 MHz`, `user_clk_out=283.13 MHz`, `dma_clk_125m=160.85 MHz`, `controller_clk=131.48 MHz`, `clk200_1_bufg=341.18 MHz`) |
| Pure-PCIe Update-Slot (`0x0180_0000`) flash | **222.14 s** (Golden Slot & Barrier 1 untouched, CRC32C verified) |
| Zero-JTAG `ICAPE2` MultiBoot relink | **3.51 s** (`VENDOR=0x4F50454E`, `KID=0x00050100`) |
| Mode 0 (`CH0 -> CH1`, 2 MiB, `MAX_OUT=1 -> 16`) | **2.19 -> 4.06 GB/s** (**1.85×** speedup; saturates at `MO=4`, `0` mismatches) |
| Mode 1 (`CH0 -> CH0`, 2 MiB, `MAX_OUT=8`) | **2.01 GB/s** one-way (`0` mismatches) |
| Mode 2 (`CH0 + CH1` parallel read-sum, 2 MiB/ch) | **8.13 GB/s** aggregate (**2.00×** scaling vs single channel) |
| Dual-channel DDR3 ECC & thermal | **0 SEC / 0 DED**, `LM73 = 41.75 °C` (`soft_rst` recovery PASS) |

## Quick Start

### 1. Standalone Manifest Composition & RTL Simulation (Zero External IP)

Runs completely offline using only Python 3 and Icarus Verilog (`iverilog` + `vvp`, or Docker image `iverilog-sim:latest`):

```bash
./shell_v5/build_soc_v5_socket.sh --sim-only
```

This composes all 5 single-kernel manifests plus `combo_3k_v2`, syntax-checks generated `pre_place` scripts, and executes all 10 self-checking simulation suites (`tb_socket_bfm` × 5, `tb_soc_v5_socket`, `tb_dma_stream_bypass`, `tb_opentpu_mxu`, `tb_socket_v2_mem_arb`, `tb_socket_v2_combo`).

### 2. Full `XC7K480T` Synthesis, PnR & Bitstream Build

```bash
./third_party/fetch_external_ip.sh   # fetches pcie_7x & UberDDR3 into third_party/external/
./shell_v5/build_soc_v5_socket.sh    # runs sims + full Yosys synthesis for combo_3k_v2
KERNEL=combo_3k_v2 TOOLCHAIN=himbaechel CHIPDB_DIR=/path/to/chipdb ./shell_v5/pnr_socket.sh
```

## Related Upstream Contributions

- [`openXC7/nextpnr#399`](https://github.com/openXC7/nextpnr/pull/399) — `placer_heap`: clamp ctrl-set search to region and index sparse `constr_bels` tiles
- [`openXC7/nextpnr#398`](https://github.com/openXC7/nextpnr/pull/398) — `router2`: opt-in soft congestion-weight restart with tail protection
- [`openXC7/nextpnr#397`](https://github.com/openXC7/nextpnr/pull/397) — `docs`: note Kintex-7 `ICAP.IN_USE` support in PR guide
- [`openXC7/nextpnr#396`](https://github.com/openXC7/nextpnr/pull/396) — `place`: enforce `testRegion` in refine passes and disjoint `PlacePartition` splits
- [`openXC7/nextpnr#395`](https://github.com/openXC7/nextpnr/pull/395) — `placer_heap`: preserve cell strength and cluster entries on `try_place_cluster` rollback
- [`openXC7/nextpnr#394`](https://github.com/openXC7/nextpnr/pull/394) — `router2`: fix off-by-one boundary in MT partition binning
- [`openXC7/nextpnr#392`](https://github.com/openXC7/nextpnr/pull/392) — `placer_heap`: warn when active BEL-constrained regions overlap
- [`openXC7/nextpnr#374`](https://github.com/openXC7/nextpnr/pull/374) — `is_pip_unavail()` per-tile-type flag cache (`-7.1%` to `-10.3%` `Router2` runtime)
- [`openXC7/nextpnr#373`](https://github.com/openXC7/nextpnr/pull/373) — Buffered clock IO pin routing fix
- [`openXC7/prjxray#153`](https://github.com/openXC7/prjxray/pull/153) — Live `XC7K480T` silicon confirmations
- [`regymm/pcie_7x#6`](https://github.com/regymm/pcie_7x/pull/6) — Kintex-7 Gen2 x8 `128-bit` core
- [`AngeloJacobo/UberDDR3#47`](https://github.com/AngeloJacobo/UberDDR3/pull/47), [`#48`](https://github.com/AngeloJacobo/UberDDR3/pull/48), [`#49`](https://github.com/AngeloJacobo/UberDDR3/pull/49) — DDR3-1066 ECC & YPCB-00338-1P1 full-width support
- [`FeSens/openTPU#17`](https://github.com/FeSens/openTPU/pull/17) — BPI x16 & pure-PCIe IPROG MultiBoot silicon notes
