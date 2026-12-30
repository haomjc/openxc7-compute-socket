# Host Utilities & PCIe Transport Interface

All host tools share a single vendor-neutral transport module [`pcie_transport.py`](pcie_transport.py) supporting:

- **Windows KMDF** (`--backend win32`, default on Windows): `\\.\OpenXC7Socket0` (override via `OPENXC7_SOCKET_DEVICE` or `--device`).
- **Linux VFIO-PCI** (`--backend vfio`, default on Linux): pure-userspace Type1 IOMMU BAR0 + contiguous DMA buffer mapped at `iova_base=0x1000_0000` (pass `--device 0000:BB:DD.F`; zero kernel modules required).
- **Linux sysfs BAR0** (`--backend sysfs`): lightweight `resource0` MMIO fallback for pure-PCIe BPI flashing, `ICAPE2` MultiBoot, and CSR telemetry when VFIO/IOMMU is unavailable.
- **Offline Mock** (`MockPcieTransport`): in-memory BAR0 + DMA buffer fake for unit tests.

## Linux VFIO Quick Start

```bash
# Bind endpoint (e.g. 0000:01:00.0) to vfio-pci, then:
python3 host/pcie_update_and_boot.py --backend vfio --device 0000:01:00.0 --status
python3 host/hil_verify_combo_3k_v2.py --backend vfio --device 0000:01:00.0
```

## Scripts

- `pcie_transport.py` — Unified `Win32PcieBar0DmaTransport`, `LinuxVfioPcieTransport`, `LinuxSysfsBar0Transport`, `MockPcieTransport`, and `create_pcie_transport()`.
- `pcie_update_and_boot.py` — Pure-PCIe BPI x16 NOR Flash programmer (Update Slot `0x0180_0000` only; Golden Slot and XAPP1247 Barrier 1 locked) and zero-JTAG `ICAPE2` MultiBoot trigger.
- `hil_verify_vec_mac.py` — Live-silicon HIL verification for `vec_mac_512_v1` (dual-channel DDR3-1066 ECC).
- `hil_verify_stream_xform.py` — Live-silicon HIL verification for `stream_xform_256_v1` (AXIS-256 stream bypass).
- `hil_verify_opentpu_mxu.py` — Live-silicon HIL verification for `opentpu_mxu_v1` (4×8 systolic INT8 MXU).
- `hil_verify_combo_3k_v2.py` — 6-in-1 concurrent live-silicon HIL suite for Compute Socket v2 (`combo_3k_v2`).
- `test_pcie_transport.py` — Offline unit tests for VFIO constants/structs, `MockPcieTransport`, and backend routing.

Any custom driver can plug in by exposing:
`get_info()`, `read32(addr)`, `write32(addr, value)`, `bar0_batch(ops)`, `write_dma_buffer(data, offset=0)`, `read_dma_buffer(length, offset=0)`, and `restore_pci_config_after_multiboot()`.
