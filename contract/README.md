# Compute Socket v1 — Standard 4-Plane Plug-and-Play Contract (Layer A)

Clean MIT / Apache-2.0 contract decoupling a solidified PCIe+DDR3+BPI Shell from arbitrary proprietary or open-source compute kernels on `XC7K480T-2` (`YPCB-00338-1P1`).

## BAR0 Address Map (4 KiB)
| Range | Owner | Description |
| --- | --- | --- |
| `0x000..0x0FF` | Shell Core | `P8D3` magic, PCIe/DDR3/ECC/LM73/SMBus/oscillator telemetry (unchanged from v4) |
| `0x100..0x2FF` | Shell Portal | Channel-local 512b+64b host burst portal buffers (unchanged from v4) |
| `0x300..0x360` | Shell Periph | BPI x16 Flash, ICAPE2 MultiBoot, 128b BM-DMA CSRs (unchanged from v4) |
| `0x364` | Shell ID | `32'h534F_434B` (`"SOCK"`) indicating Compute Socket v1 Shell |
| `0x380` | Supervisor | `REG_SOCK_CTRL`: `[0]=soft_rst`, `[1]=clr_sticky`, `[2]=ch0_drain_req`, `[3]=ch1_drain_req` |
| `0x384` | Supervisor | `REG_SOCK_STATUS`: `[0]=comp_clk_alive`, `[1]=comp_rst_active`, `[2]=csr_timeout_sticky`, `[3]=c0_quiescent`, `[4]=c1_quiescent`, `[5]=c0_en`, `[6]=c1_en`, `[7]=axis_en` |
| `0x800..0xFFF` | Compute Slot | 2 KiB kernel CSR window routed through `compute_socket_csr_cdc` (`local_addr = bar0[10:0]`) |

## Standard Discovery Header (inside Compute Slot `0x000..0x024`)
- `0x000`: `MAGIC` = `32'h534F_434B` (`"SOCK"`)
- `0x004`: `ABI_VER` = `32'h0001_0000`
- `0x008`: `VENDOR_ID`
- `0x00C`: `KERNEL_ID`
- `0x010`: `CAP_FLAGS` (`bit0=CH0`, `bit1=CH1`, `bit2=AXIS256`, `bit3=DSP48`, `bit4=SELFTEST`)
- `0x014`: `CLK_KHZ`
- `0x018`: `CTRL` (`[0]=START`, `[1]=ABORT`, `[2]=CLR_DONE`, W1P)
- `0x01C`: `STATUS` (`[0]=BUSY`, `[1]=DONE_STICKY`, `[2]=ERR_STICKY`)
- `0x020`: `CYCLE_CNT`
- `0x024`: `SCRATCH` (RW 32-bit)

## 4-Plane Guarantees
1. **Control**: 4-phase toggle CDC (`sys_clk` <-> `comp_clk`) with 1024-cycle anti-hang watchdog (`0xDEAD_50C0` timeout sentinel, `0xDEAD_50C1` in-reset sentinel). Soft reset clears timeout lock cleanly.
2. **Memory**: Native 512-bit ECC-protected DDR3 burst ports (CH0 / CH1), crossing `comp_clk` <-> `sys_clk` via 17 `RAMB36E1` SDP slices per enabled channel (`0` `RAM32M`, `0` `SRL`). Shell reserves `aux=6` (WR) and `aux=7` (RD) with transparent Hsiao (72,64) SECDED encoding/decoding and a hardware read-return credit guard preventing overflow.
3. **Stream Bypass (Plane 3 `AXIS-256`)**: When `enable_axis: true`, `compute_socket_axis_cdc` bridges `dma_clk_125m` (125 MHz, 4.0 GB/s wire) <-> `comp_clk` (200 MHz) via 2 × 5 = 10 `RAMB36E1` SDP slices (`0` `RAM32M`, `0` `SRL`), carrying `{tlast, tkeep[31:0], tdata[255:0]}`. Setting `REG_DMA_CTRL[7]` (`0x340`, `i_cmd_stream_bypass`) routes H2C/C2H DMA directly between PCIe TLPs and the compute kernel, bypassing DDR3 completely (with instant error rejection `o_err_cpl=1` if `enable_axis: false`). When `enable_axis: false`, `compute_socket_axis_cdc` compiles down to `0` LUTs / `0` BRAMs.
   Reference kernel: `kernels/stream_xform_256_v1/` (`16 × int16` affine DSP48E1 pipeline @ 200 MHz = 6.4 GB/s).
4. **Clock / Reset**: Kernel runs on an isolated `comp_clk` (`clk200_0_bufg`, 200 MHz). Reset release waits for `sys_rst_n && !soft_rst && mem_quiescent`.

## `kernel.json` Manifest Fields
Required fields validated by `tools/compose_soc.py`:
`name`, `version`, `license`, `vendor_id`, `kernel_id`, `enable_ch0`, `enable_ch1`, `enable_axis`, `target_clk_mhz`, `rtl_files`.
