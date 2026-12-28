# Host Utilities & PCIe Transport Interface

All host tools share a single vendor-neutral transport module [`pcie_transport.py`](pcie_transport.py) targeting a Win32 KMDF PCIe BAR0/DMA device node (default `\\.\OpenXC7Socket0`, configurable via `OPENXC7_SOCKET_DEVICE` or `--device`).

## Scripts

- `pcie_transport.py` — Shared `Win32PcieBar0DmaTransport` wrapper (batched BAR0 read/write, H2C/C2H DMA buffer transfers, post-MultiBoot PCI config restore).
- `pcie_update_and_boot.py` — Pure-PCIe BPI x16 NOR Flash programmer (Update Slot `0x0180_0000` only; Golden Slot and XAPP1247 Barrier 1 are hardware/software locked) and zero-JTAG `ICAPE2` MultiBoot trigger.
- `hil_verify_vec_mac.py` — Live-silicon HIL verification for `vec_mac_512_v1` (dual-channel DDR3-1066 ECC).
- `hil_verify_stream_xform.py` — Live-silicon HIL verification for `stream_xform_256_v1` (AXIS-256 stream bypass).
- `hil_verify_opentpu_mxu.py` — Live-silicon HIL verification for `opentpu_mxu_v1` (4×8 systolic INT8 MXU).
- `hil_verify_combo_3k_v2.py` — 6-in-1 concurrent live-silicon HIL suite for Compute Socket v2 (`combo_3k_v2`).

Any Linux/macOS/custom driver can plug in by exposing the same methods:
`get_info()`, `read32(addr)`, `write32(addr, value)`, `bar0_batch(ops)`, `dma_write(offset, data)`, `dma_read(offset, length)`, and `restore_pci_config_after_multiboot()`.
