# Compute Socket v2 — Multi-Kernel Concurrent Meta-Fabric

Compute Socket v2 layers a **multi-slot concurrent fabric** inside the existing Compute Socket v1 `u_compute_zone` boundary (`compute_kernel_top`), keeping **Shell v5** (`PCIe Gen2 x8`, dual-channel `DDR3-1066 ECC`, `128-bit BM-DMA`, `CDC` bridges, `BPI`, `ICAPE2`) **100% unmodified**.

## Design Goals
- Load multiple proprietary or open-source v1 kernels into **one single FPGA bitstream** without modifying any kernel's RTL.
- True **concurrent execution** across independent planes (e.g., `vec_mac_512_v1` saturating DDR3 CH0+CH1 while `stream_xform_256_v1` or `opentpu_mxu_v1` processes `AXIS-256` traffic).
- Runtime **single-slot AXIS switching** and **2-stage hardware stream chaining** (`DMA -> slot_a -> registered_slice -> slot_b -> DMA`) with packet-boundary latching (`!in_pkt`).
- Per-slot independent reset (`SLOT_RST_MASK`) and instant reset-ack sentinel (`0xDEAD_50C1`) so resetting one slot never hangs BAR0.
- Zero `RAM32M` and zero `SRL` inferred in arbitration/crossbar logic (pure-FF 32-deep tag rings for `N >= 2`; zero-LUT pass-through for `N == 1`).

## BAR0 `0x800..0xFFF` (2 KiB) Address Slicing
| Local Offset | BAR0 Offset | Owner | Description |
| --- | --- | --- | --- |
| `0x000..0x0FF` | `0x800..0x8FF` | Fabric | Discovery header (`ABI_VER=0x0002_0000`), `SLOT_RST_MASK`, `AXIS_ROUTE_CFG`, `AXIS_ROUTE_ACT`, slot directory table |
| `0x100..0x1FF` | `0x900..0x9FF` | Slot 0 | 256 B forwarded CSR window (`local_addr = {3'd0, i_csr_addr[7:0]}`) |
| `0x200..0x2FF` | `0xA00..0xAFF` | Slot 1 | 256 B forwarded CSR window |
| `0x300..0x3FF` | `0xB00..0xBFF` | Slot 2 | 256 B forwarded CSR window |
| `0x400..0x7FF` | `0xC00..0xFFF` | Slots 3..6 | Optional additional 256 B slot windows (up to 7 slots total) |

## Fabric Control Registers (`0x000..0x0FF`)
- `0x000` `MAGIC` (RO): `0x534F_434B` (`"SOCK"`)
- `0x004` `ABI_VER` (RO): `0x0002_0000`
- `0x008` `VENDOR_ID` (RO): `0x4F50_454E` (`"OPEN"`)
- `0x00C` `KERNEL_ID` (RO): `0x0002_FFFF` (Multi-slot Meta-Kernel)
- `0x010` `CAP_FLAGS` (RO): OR of all instantiated slots' capabilities
- `0x014` `CLK_KHZ` (RO): `200000`
- `0x018` `SLOT_COUNT` (RO): number of instantiated slots (`N`)
- `0x01C` `SLOT_RST_MASK` (RW): bit `i = 1` holds slot `i` in reset (default `0`)
- `0x020` `AXIS_ROUTE_CFG` (RW): `[0]=CHAIN_EN`, `[3:1]=STAGE0_SLOT_ID`, `[6:4]=STAGE1_SLOT_ID`
- `0x024` `SCRATCH` (RW): default `0x534F_4332` (`"SOC2"`)
- `0x028` `AXIS_ROUTE_ACT` (RO): `[0]=chain_en_act`, `[3:1]=s0_act`, `[6:4]=s1_act`, `[8]=ch_slice_vld`, `[9]=in_pkt`, `[15:10]=out_pkt_cnt`, `[31:24]=n_slots`
- `0x030 + 8*i` (RO): `slot[i]` `KERNEL_ID`
- `0x034 + 8*i` (RO): `slot[i]` `CAP_FLAGS` (bits `[31:16]` preserve `SLOT_CAPS_META`, bits `[4:0]` = standard `SOCK_CAP_*`)

## Plane Arbitration & Crossbar Guarantees
1. **Plane 1 / Plane 2 (`socket_v2_mem_arb.v`)**: Parameterizable round-robin 512-bit DDR3 burst arbiter (`N_MASTERS = 1..4`). Tracks read and write owners in separate 32-entry pure-FF ring FIFOs (`rd_owner_fifo`, `wr_owner_fifo`), stalls request acceptance if the target FIFO is full, routes `i_rd_valid` / `i_wr_done` strictly in order to the owning master, and bypasses with zero logic when `N_MASTERS == 1`.
2. **Plane 3 (`socket_v2_axis_xbar.v`)**: Parameterizable 256-bit AXIS crossbar (`N_AXIS = 1..4`). Switches cleanly at packet boundaries (`!s_in_pkt && m_out_cnt == 0 && !ch_vld`). In 2-stage chain mode (`CHAIN_EN=1` and `s0 != s1`), a registered 1-beat pipeline slice breaks the combinational path between `stage0.M_AXIS` and `stage1.S_AXIS`. When `s0 == s1`, it safely degrades to single-stage mode.

## Reference 3-Kernel Combo (`kernels/combo_3k_v2/multi_kernel.json`)
- Slot 0 (`0x100`): `vec_mac_512_v1` (CH0+CH1, 48 DSP48E1)
- Slot 1 (`0x200`): `stream_xform_256_v1` (AXIS-256, 16 DSP48E1)
- Slot 2 (`0x300`): `opentpu_mxu_v1` (AXIS-256, 32 DSP48E1)
- Total: **96 DSP48E1**, **95 RAMB36E1** (`52 shell + 34 mem + 9 axis`), **8 RAMB18E1**, **13 RAM32M** (0 new `RAM32M`), **0 SRL**.
