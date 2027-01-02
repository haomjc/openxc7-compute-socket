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
  - `pr_mve_a` / `pr_mve_b` (minimal pure-logic DPR kernels, `step=+1` / `step=+7`, `0` BRAM, `0` DSP48E1, MIT)
  - `riscv_vex_v1` (RV32IM `VexRiscv` CPU kernel executing C firmware from CH0 ECC DDR3 via `contract/wb32_to_native512_rmw_bridge.v`, with BAR0 console FIFOs and CLINT, MIT)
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

Multi-outstanding AXI4-512 dual-channel benchmark (`axi_len=15`, `clk=200 MHz`, `88 RAMB36E1`, `8 RAMB18E1`, `0 DSP48E1`, `0 SRL`, `u_rdata_fifo` `EXTRA_OUT_REG=1` with `DOA_REG=0`):

| Metric | Measured Result |
| --- | --- |
| Physical clock closure (`nextpnr-himbaechel`, v5 `seed=8`) | `clk200_0_bufg=200.96 MHz`, `user_clk_out=293.17 MHz` (PASS @ `289.86`), `dma_clk_125m=131.08 MHz`, `controller_clk=129.28 MHz` (PASS @ `114.94`), `clk200_1_bufg=395.88 MHz` |
| Pure-PCIe Update-Slot (`0x0180_0000`) flash | **225.47 s** (v4: 222.14 s; Golden Slot & Barrier 1 untouched, CRC32C `0x9EBB71EA` verified) |
| Zero-JTAG `ICAPE2` MultiBoot relink | **3.51 s** (`VENDOR=0x4F50454E`, `KID=0x00050100`, `ddr3_status=0xFE310000`) |
| Mode 0 (`CH0 -> CH1`, 1–4 MiB, `MAX_OUT=1 -> 16`) | **2.13 -> 4.07 GB/s** one-way / **8.13 GB/s** aggregate (`4m_mo16_4kb`, `0` mismatches; `1m_mo1_64b`: `0.28 GB/s`) |
| Mode 1 (`CH0 -> CH0`, 256 KiB / 2 MiB, `MAX_OUT=8`) | **3.89 GB/s** agg (256 KiB) / **2.01 GB/s** one-way (2 MiB, `0` mismatches) |
| Mode 2 (`CH0 + CH1` parallel read-sum, 8 MiB total) | **8.13 GB/s** aggregate (`0` mismatches, `peak(c0=13, c1=13)` @ 4 KiB bursts / `16,16` @ 1 KiB) |
| Dual-channel DDR3 ECC & thermal | **0 SEC / 0 DED**, `LM73 = 40.25–40.50 °C` (`soft_rst` recovery PASS) |

### PCIe Gen2 x8 H2C/C2H DMA A/B Progression (`pcie_7s_bm_dma_128.v`)

Measured on live silicon (`YPCB-00338-1P1`, `XC7K480T-2`, 2 MiB unless noted, `0` mismatches, `0` ECC):

| Stage | `DCMD` (`MPS` / `MRRS`) | CH0 H2C / C2H | Dual `chsel=2` H2C / C2H | Wire-Only H2C / C2H | Notes |
| --- | --- | --- | --- | --- | --- |
| 128 B-chunked baseline (`256 KiB`, 2,048 cmds) | `0x2810` (`128 B` / `512 B`) | **0.161** / 2.109 GB/s | — | — | Host wall: `0.0028 GB/s` (`94.8 ms`) |
| v4 Rank 0 unchunked (`128 B MRd`) | `0x2810` (`128 B` / `512 B`) | 2.050 / 2.114 GB/s (peak `2.349` @ 16 KiB) | 2.586 / 3.189 GB/s | 2.492 / 3.196 GB/s | `16.1×` H2C dual vs 128 B baseline |
| **v5 Rank 1+2+3a (`16-tag × 512 B MRd`)** | `0x2030` (`256 B` / `512 B`) | 2.049 / 2.114 GB/s (peak **`2.813`** @ 16 KiB) | **`3.523`** / **`3.552`** GB/s (`2.838` wall) | **`3.523`** / **`3.555`** GB/s | **`22.0×`** H2C dual vs baseline; 4 KiB crossing (`0x1E80`) 6/6 PASS (`3.368 GB/s` @ 64 KiB `chsel=2`) |

> **Warm `ICAPE2` MultiBoot `cfg_dcommand` caveat & Track 2 fix**: On cold boot / BIOS enumeration, both Root Port and Endpoint negotiate `DCMD=0x00002030` (`MPS=256 B`, `NoSnoop=0`, `MRRS=512 B`, `RO=1`). After a live `ICAPE2` MultiBoot reload without OS re-enumeration, the `PCIE_2_1` Endpoint `Device Control` resets to `0x00002810` (`MPS=128 B`). `pcie_7s_bm_dma_128.v` now clamps `MRd <= 128 B` when `!u_mps_256_q`, and standalone `shell_v5/rtl/pcie_cfg_dcmd_restore.v` restores `cfg_dcommand` (`0x2810 -> 0x2030`) via UG477 `cfg_mgmt_*`.

### Live Silicon Dynamic Partial Reconfiguration (`XC7K480T-2`, `pr_mve_a` ↔ `pr_mve_b`)

Verified end-to-end over PCIe with zero JTAG using `shell_v5/rtl/icap_dpr_ctrl.v`, `contract/pr_decoupler.v`, `shell_v5/rtl/pcie_cfg_dcmd_restore.v`, and `tools/gen_partial_bit.py` (candidates surveyed in `docs/large_pr_window_candidates.json`):

| Metric | Measured Result |
| --- | --- |
| `ICAPE2` site & PR window | `CFG_CENTER_MID_X61Y188.ICAP.IN_USE`, `pr_window=[98, 209, 114, 259]` (`half=1, row=0, col=38..45`, `0x0200982D`) |
| Track 2 `DCMD` fallback & restore | `MPS=128 B` fallback PASS; `0x2810 -> 0x2030` (`status=0x5A3C0005`), **4 MiB** DMA verified, `0` ECC |
| `ICAPE2` readback & hardware firewall | `IDCODE=0x23751093` (rev 2), `STAT=0x06107AFC`; out-of-window `FAR` & `IPROG` blocked (`fw_blocked=true`) |
| Live A ↔ B DPR swaps | **10 / 10 PASS** (`29,231` words / `427.25–443.69 ms` per swap, `KID=0xD0A00001` `step=+1` ↔ `0xD0B00002` `step=+7`, `CH0+CH1` 1 MiB persistence PASS, `0` ECC, `LM73 = 39.75–40.0 °C`) |
| Mid-row `FDRI` flush finding | **`FLUSH_FRAMES=1`** (`101` words): commits `COL_MAX/last_minor` without overwriting live static `COL_MAX+1/minor=0` (use 2 frames only at row boundaries) |

### Large-Window `X1Y2` RISC-V Dynamic Partial Reconfiguration (`riscv_vex_dpr_v1` ↔ `pr_ch0_xor_v1`)

Verified live over pure PCIe (zero JTAG) on `XC7K480T-2` using 100% open-source tooling (`Yosys` → `nextpnr-himbaechel` + `prwin` → `fasm2frames` → `xc7frames2bit` → `tools/gen_partial_bit.py` + `host/hil_verify_riscv_dpr.py`):

| Metric | Measured Result |
| --- | --- |
| PR window (`X1Y2`) | `pr_window=[156, 261, 304, 311]` (`SLICE_X92..189, Y100..149`: `4,900` SLICEs / `19,600` LUT6 / `39,200` FF / `60` RAMB36E1 / `120` DSP48E1) |
| Frame geometry & `REG_ICAP_DPR_WIN` | `BT=0 col 62..122` (`2,100` frames) + `BT=1 col 6..11` (`768` frames) = **`2,868` frames** (`1,159,672 B` / `289,918` words, `0x8210F87A`, `ALLOW_BT1=1`) |
| Static harness timing (`seed 8`) | `comp_clk=121.39`, `controller_clk=141.68`, `dma_clk_125m=148.32`, `user_clk_out=275.86`, `clk200_0=405.19`, `clk200_1=457.04`, `icap_clk_20m=135.21`, `PIPE_OOBCLK_IN=340.37 MHz` |
| Standalone window builds | `riscv_vex_dpr_v1` (`128.55 MHz`, `10` iter `router2`, `10` RAMB18 halves / `4` DSP48E1), `pr_ch0_xor_v1` (`218.05 MHz`, `0` BRAM / `0` DSP, `513` const outputs + `62` multi-`out` + `2` output-`reexit` crossings) |
| `ICAPE2` readback & `BT=0`/`BT=1` firewall | `IDCODE=0x23751093`, `STAT=0x06107AFC`; `bt0_col61`, `bt0_col123`, `bt1_col5`, `bt1_col12`, `cmd_iprog` all `BLOCKED (0x0000001E)` |
| Live `RV32 ↔ XOR` swaps | **3 round-trips (6 / 6 swaps) PASS** (`374.71–382.47 ms` per `1.16 MB` swap via BAR0 batch writes); RV32 prints `"HELLO YPCB RV32 OK\n"` + `0x9B497EAA` (`0.34–0.36 ms`); `pr_ch0_xor_v1` reads `0x9B497EAA` + 8-burst XOR digest; 1 MiB `CH0+CH1` persistence `0` mismatches, `ECC=0/0/0/0`, `LM73 = 41.50–41.75 °C` |

### 3-Kernel Heterogeneous `X1Y2` DPR (`riscv_vex_dpr_v1` → `vec_mac_ch0_dsp48_v1` → `pr_ch0_xor_v1`)

Built with one-command `tools/build_dpr_kernel.py` using the sparse window-only frame pipeline (`--window-only` → `fasm2frames --sparse` → `--window-frames`, verified bit-exact SHA-256 against full-chip `fasm2frames`: `14.64 s` for `pr_ch0_xor_v1`, `59.98 s` for `riscv_vex_dpr_v1`, `112.54 s` total RTL-to-partial for 48-DSP `vec_mac_ch0_dsp48_v1` `seed 2` @ `211.77 MHz`):

| Metric | Measured Result |
| --- | --- |
| 3-kernel endurance (`X1Y2`, `2,868` frames) | **10 cycles / 30 / 30 live swaps PASS** (`387.5–400.08 ms`, avg `393.53 ms` via BAR0 batch) |
| 48-DSP48E1 MAC (`KID=0xD0C00048`) | 512/512 walking-1 clean; 256 bursts (`24,576` MAC ops, 16 KiB `Z`, `DOT_ACC=456192`) bit-exact |
| Cross-kernel DDR3 handoff (`MAC → XOR`) | `pr_ch0_xor_v1` reads `Z[0x18000]` directly: `XOR_DIGEST=0xFE40FEC0` exact |
| RV32IM reboot (`KID=0x52563332`) | `"HELLO YPCB RV32 OK\n"` + `0x9B497EAA` on every cycle |
| DDR3 persistence / ECC / thermals | CH0+CH1 1 MiB `0` mismatches, **`ECC=0/0/0/0`**, **`LM73=41.75–42.0 °C`** |

## Quick Start

### 1. Standalone Manifest Composition & RTL Simulation (Zero External IP)

Runs completely offline using only Python 3 and Icarus Verilog (`iverilog` + `vvp`, or Docker image `iverilog-sim:latest`):

```bash
./shell_v5/build_soc_v5_socket.sh --sim-only
```

This composes all single-kernel manifests (`kernel.json` and `manifest.json`, including `pr_mve_a`, `pr_mve_b`, and `riscv_vex_v1`) plus `combo_3k_v2`, syntax-checks generated `pre_place` scripts, and executes all standalone Icarus Verilog simulation suites (including `tb_pcie_dma_ext_cpld` 8/8, `tb_pcie_cfg_dcmd_restore`, `tb_icap_dpr_ctrl`, `tb_pr_decoupler`, `tb_wb32_to_native512_rmw_bridge`, `tb_riscv_vex_v1`, and `tb_pr_ch0_xor_v1`).

### 2. Full `XC7K480T` Synthesis, PnR & Bitstream Build

```bash
./third_party/fetch_external_ip.sh   # fetches pcie_7x & UberDDR3 into third_party/external/
./shell_v5/build_soc_v5_socket.sh    # runs sims + full Yosys synthesis for combo_3k_v2
KERNEL=combo_3k_v2 TOOLCHAIN=himbaechel CHIPDB_DIR=/path/to/chipdb ./shell_v5/pnr_socket.sh
```

## Related Upstream Contributions

- [`openXC7/nextpnr#411`](https://github.com/openXC7/nextpnr/pull/411) — `xilinx`: avoid empty-window BRAM packing crash in PR builds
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
