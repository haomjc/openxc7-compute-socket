#!/usr/bin/env python3
"""Offline unit tests for host/pcie_transport.py."""
from __future__ import annotations

import ctypes
from pathlib import Path
import sys
import unittest

HOST_DIR = Path(__file__).resolve().parent
if str(HOST_DIR) not in sys.path:
    sys.path.insert(0, str(HOST_DIR))

import pcie_transport as pt  # noqa: E402


class TestPcieTransport(unittest.TestCase):
    def test_vfio_ioctl_constants_and_structs(self) -> None:
        self.assertEqual(pt.VFIO_GET_API_VERSION, 0x3B64)
        self.assertEqual(pt.VFIO_CHECK_EXTENSION, 0x3B65)
        self.assertEqual(pt.VFIO_SET_IOMMU, 0x3B66)
        self.assertEqual(pt.VFIO_GROUP_GET_STATUS, 0x3B67)
        self.assertEqual(pt.VFIO_GROUP_SET_CONTAINER, 0x3B68)
        self.assertEqual(pt.VFIO_GROUP_GET_DEVICE_FD, 0x3B6A)
        self.assertEqual(pt.VFIO_DEVICE_GET_REGION_INFO, 0x3B6C)
        self.assertEqual(pt.VFIO_IOMMU_MAP_DMA, 0x3B71)
        self.assertEqual(pt.VFIO_IOMMU_UNMAP_DMA, 0x3B72)

        self.assertEqual(ctypes.sizeof(pt.VfioGroupStatus), 8)
        self.assertEqual(ctypes.sizeof(pt.VfioRegionInfo), 32)
        self.assertEqual(ctypes.sizeof(pt.VfioIommuType1DmaMap), 32)
        self.assertEqual(ctypes.sizeof(pt.VfioIommuType1DmaUnmap), 24)

    def test_normalize_pci_bdf(self) -> None:
        self.assertEqual(pt._normalize_pci_bdf("0000:0A:00.0"), "0000:0a:00.0")
        self.assertEqual(pt._normalize_pci_bdf("/sys/bus/pci/devices/0000:01:00.0/"), "0000:01:00.0")
        with self.assertRaises(ValueError):
            pt._normalize_pci_bdf("invalid-bdf")

    def test_mock_transport_roundtrip(self) -> None:
        with pt.MockPcieTransport(bar0_bytes=4096, dma_buffer_size=4096, dma_phys_addr=0x2000_0000) as tr:
            info = tr.get_info()
            self.assertEqual(info["bar0_bytes"], 4096)
            self.assertEqual(info["dma_buf_bytes"], 4096)
            self.assertEqual(info["dma_phys_addr"], 0x2000_0000)

            tr.write32(0x364, 0x534F_434B)
            self.assertEqual(tr.read32(0x364), 0x534F_434B)

            res = tr.bar0_batch([
                (pt.SOCK_OP_WRITE32, 0x350, 0x1234, 0),
                (pt.SOCK_OP_READ32, 0x350, 0, 0),
                (pt.SOCK_OP_READ32, 0x364, 0, 0),
            ])
            self.assertEqual(res, [0x1234, 0x1234, 0x534F_434B])

            payload = bytes(range(256))
            tr.write_dma_buffer(payload, offset=64)
            self.assertEqual(tr.read_dma_buffer(256, offset=64), payload)
            with self.assertRaises(ValueError):
                tr.write_dma_buffer(b"x" * 100, offset=4050)
            with self.assertRaises(ValueError):
                tr.read_dma_buffer(100, offset=4050)
            with self.assertRaises(ValueError):
                tr.read32(0x03)

            tr.restore_pci_config_after_multiboot()
            self.assertEqual(tr.restored_count, 1)
        self.assertTrue(tr.closed)

    def test_factory_validation(self) -> None:
        with self.assertRaises(ValueError):
            pt.create_pcie_transport(None, backend="vfio")
        with self.assertRaises(ValueError):
            pt.create_pcie_transport(None, backend="sysfs")
        with self.assertRaises(ValueError):
            pt.create_pcie_transport(None, backend="bogus")

    def test_batch_codec(self) -> None:
        raw = pt.Win32PcieBar0DmaTransport.encode_bar0_batch([
            (pt.SOCK_OP_WRITE32, 0x100, 0xDEADBEEF, 0),
            (pt.SOCK_OP_READ32, 0x100, 0, 0),
        ])
        self.assertEqual(len(raw), 32)
        self.assertEqual(pt.Win32PcieBar0DmaTransport.decode_bar0_batch(raw), [0xDEADBEEF, 0])


if __name__ == "__main__":
    unittest.main()
