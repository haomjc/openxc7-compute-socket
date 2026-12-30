#!/usr/bin/env python3
"""Vendor-neutral PCIe BAR0/DMA transport layer for OpenXC7 Compute Socket.

Supports:
  - ``Win32PcieBar0DmaTransport``: Windows KMDF BAR0 + CommonBuffer DMA driver.
  - ``LinuxVfioPcieTransport``: Pure-userspace Linux VFIO-PCI (Type1 IOMMU, zero kernel module).
  - ``LinuxSysfsBar0Transport``: Lightweight Linux sysfs ``resource0`` BAR0-only fallback.
  - ``MockPcieTransport``: In-memory BAR0/DMA fake for offline unit testing.

Override the default device path via ``OPENXC7_SOCKET_DEVICE`` or ``--device``.
"""
from __future__ import annotations

from collections.abc import Sequence
import ctypes
import mmap
import os
import re
import struct
from typing import Any

if os.name == "nt":
    from ctypes import wintypes

DEFAULT_WIN32_DEVICE_PATH = os.environ.get("OPENXC7_SOCKET_DEVICE", r"\\.\OpenXC7Socket0")
DEFAULT_LINUX_PCI_BDF = os.environ.get("OPENXC7_SOCKET_DEVICE", "")
SOCK_OP_READ32 = 0
SOCK_OP_WRITE32 = 1
SOCK_MAX_BAR0_BATCH = 2048

IOCTL_SOCKET_GET_INFO = (0x8000 << 16) | (0x800 << 2)
IOCTL_SOCKET_BAR0_BATCH = (0x8000 << 16) | (0x801 << 2)
IOCTL_SOCKET_DMA_WRITE = (0x8000 << 16) | (0x802 << 2)
IOCTL_SOCKET_DMA_READ = (0x8000 << 16) | (0x803 << 2)
IOCTL_SOCKET_RESTORE_PCI_CFG = (0x8000 << 16) | (0x804 << 2)

# Linux VFIO ioctl numbers (include/uapi/linux/vfio.h): _IO(';', nr)
VFIO_TYPE = ord(";")
VFIO_BASE = 100


def _vfio_io(nr: int) -> int:
    return (VFIO_TYPE << 8) | (VFIO_BASE + nr)


VFIO_GET_API_VERSION = _vfio_io(0)          # 100 -> 0x3B64
VFIO_CHECK_EXTENSION = _vfio_io(1)          # 101 -> 0x3B65
VFIO_SET_IOMMU = _vfio_io(2)                # 102 -> 0x3B66
VFIO_GROUP_GET_STATUS = _vfio_io(3)         # 103 -> 0x3B67
VFIO_GROUP_SET_CONTAINER = _vfio_io(4)      # 104 -> 0x3B68
VFIO_GROUP_GET_DEVICE_FD = _vfio_io(6)      # 106 -> 0x3B6A
VFIO_DEVICE_GET_REGION_INFO = _vfio_io(8)   # 108 -> 0x3B6C
VFIO_IOMMU_MAP_DMA = _vfio_io(13)           # 113 -> 0x3B71
VFIO_IOMMU_UNMAP_DMA = _vfio_io(14)         # 114 -> 0x3B72

VFIO_API_VERSION = 0
VFIO_TYPE1_IOMMU = 1
VFIO_GROUP_FLAGS_VIABLE = 1 << 0
VFIO_DMA_MAP_FLAG_READ = 1 << 0
VFIO_DMA_MAP_FLAG_WRITE = 1 << 1
VFIO_PCI_BAR0_REGION_INDEX = 0
VFIO_PCI_CONFIG_REGION_INDEX = 7

_BDF_RE = re.compile(r"^[0-9a-fA-F]{4}:[0-9a-fA-F]{2}:[0-9a-fA-F]{2}\.[0-7]$")


class VfioGroupStatus(ctypes.Structure):
    _fields_ = [("argsz", ctypes.c_uint32), ("flags", ctypes.c_uint32)]


class VfioRegionInfo(ctypes.Structure):
    _fields_ = [
        ("argsz", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("index", ctypes.c_uint32),
        ("cap_offset", ctypes.c_uint32),
        ("size", ctypes.c_uint64),
        ("offset", ctypes.c_uint64),
    ]


class VfioIommuType1DmaMap(ctypes.Structure):
    _fields_ = [
        ("argsz", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("vaddr", ctypes.c_uint64),
        ("iova", ctypes.c_uint64),
        ("size", ctypes.c_uint64),
    ]


class VfioIommuType1DmaUnmap(ctypes.Structure):
    _fields_ = [
        ("argsz", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("iova", ctypes.c_uint64),
        ("size", ctypes.c_uint64),
    ]


def _normalize_pci_bdf(bdf: str) -> str:
    s = str(bdf).strip()
    if s.startswith("/sys/bus/pci/devices/"):
        s = s.rstrip("/").split("/")[-1]
    if not _BDF_RE.match(s):
        raise ValueError(f"Expected Linux PCI BDF like '0000:01:00.0', got {bdf!r}")
    return s.lower()


class Win32PcieBar0DmaTransport:
    """Windows KMDF PCIe BAR0 MMIO + 64-bit CommonBuffer DMA transport."""

    _GENERIC_READ = 0x80000000
    _GENERIC_WRITE = 0x40000000
    _OPEN_EXISTING = 3
    _INVALID_HANDLE_VALUE = -1

    def __init__(self, device_path: str = DEFAULT_WIN32_DEVICE_PATH) -> None:
        if os.name != "nt":
            raise RuntimeError("Win32PcieBar0DmaTransport is only supported on Windows")
        self._device_path = str(device_path)
        self._k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        self._k32.CreateFileW.argtypes = [
            wintypes.LPCWSTR,
            wintypes.DWORD,
            wintypes.DWORD,
            ctypes.c_void_p,
            wintypes.DWORD,
            wintypes.DWORD,
            wintypes.HANDLE,
        ]
        self._k32.CreateFileW.restype = ctypes.c_void_p
        self._k32.DeviceIoControl.argtypes = [
            ctypes.c_void_p,
            wintypes.DWORD,
            ctypes.c_void_p,
            wintypes.DWORD,
            ctypes.c_void_p,
            wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD),
            ctypes.c_void_p,
        ]
        self._k32.DeviceIoControl.restype = wintypes.BOOL
        self._k32.CloseHandle.argtypes = [ctypes.c_void_p]
        self._k32.CloseHandle.restype = wintypes.BOOL

        handle = self._k32.CreateFileW(
            self._device_path,
            self._GENERIC_READ | self._GENERIC_WRITE,
            0,
            None,
            self._OPEN_EXISTING,
            0,
            None,
        )
        invalid_ptr = ctypes.c_void_p(self._INVALID_HANDLE_VALUE).value
        if not handle or handle == invalid_ptr:
            err = ctypes.get_last_error()
            raise FileNotFoundError(f"Failed to open {self._device_path} (Win32 error {err})")
        self._handle = handle
        self._info = self.get_info()

    def _ioctl(self, code: int, in_bytes: bytes, out_size: int) -> bytes:
        in_buf = ctypes.create_string_buffer(in_bytes, len(in_bytes)) if in_bytes else None
        out_buf = ctypes.create_string_buffer(out_size) if out_size > 0 else None
        returned = wintypes.DWORD(0)
        ok = self._k32.DeviceIoControl(
            self._handle,
            int(code) & 0xFFFFFFFF,
            in_buf,
            len(in_bytes),
            out_buf,
            out_size,
            ctypes.byref(returned),
            None,
        )
        if not ok:
            err = ctypes.get_last_error()
            raise OSError(err, f"DeviceIoControl(0x{code:08X}) failed with Win32 error {err}")
        return out_buf.raw[: returned.value] if out_buf is not None else b""

    @staticmethod
    def encode_bar0_batch(ops: Sequence[tuple[int, int, int, int]]) -> bytes:
        buf = bytearray(len(ops) * 16)
        for idx, (op, off, val, mask) in enumerate(ops):
            off_i = int(off)
            if off_i < 0 or (off_i & 3) != 0:
                raise ValueError(f"Unaligned BAR0 offset 0x{off_i:X}")
            struct.pack_into(
                "<IIII",
                buf,
                idx * 16,
                int(op) & 0xFFFFFFFF,
                off_i,
                int(val) & 0xFFFFFFFF,
                int(mask) & 0xFFFFFFFF,
            )
        return bytes(buf)

    @staticmethod
    def decode_bar0_batch(raw: bytes) -> list[int]:
        if len(raw) % 16 != 0:
            raise ValueError(f"Unexpected SOCKET_BAR0_OP output length {len(raw)}")
        return [struct.unpack_from("<I", raw, off + 8)[0] for off in range(0, len(raw), 16)]

    def get_info(self) -> dict[str, int]:
        raw = self._ioctl(IOCTL_SOCKET_GET_INFO, b"", 24)
        bar0_bytes, dma_bytes, dma_phys, ven_dev, pci_cmd = struct.unpack("<IIQII", raw)
        return {
            "bar0_bytes": bar0_bytes,
            "dma_buf_bytes": dma_bytes,
            "dma_phys_addr": dma_phys,
            "vendor_device_id": ven_dev,
            "pci_command": pci_cmd,
        }

    @property
    def dma_phys_addr(self) -> int:
        return int(self._info["dma_phys_addr"])

    @property
    def dma_buffer_size(self) -> int:
        return int(self._info["dma_buf_bytes"])

    def bar0_batch(self, ops: Sequence[tuple[int, int, int, int]]) -> list[int]:
        out: list[int] = []
        for start in range(0, len(ops), SOCK_MAX_BAR0_BATCH):
            chunk = ops[start : start + SOCK_MAX_BAR0_BATCH]
            raw_in = self.encode_bar0_batch(chunk)
            raw_out = self._ioctl(IOCTL_SOCKET_BAR0_BATCH, raw_in, len(raw_in))
            out.extend(self.decode_bar0_batch(raw_out))
        return out

    def read32(self, addr: int) -> int:
        return self.bar0_batch([(SOCK_OP_READ32, int(addr), 0, 0)])[0]

    def write32(self, addr: int, value: int) -> None:
        self.bar0_batch([(SOCK_OP_WRITE32, int(addr), int(value) & 0xFFFFFFFF, 0)])

    def write_dma_buffer(self, data: bytes | bytearray | memoryview, offset: int = 0) -> None:
        payload = bytes(data)
        if not payload:
            return
        off = int(offset)
        if off < 0 or off + len(payload) > self.dma_buffer_size:
            raise ValueError(f"DMA write out of bounds: offset={off}, len={len(payload)}, cap={self.dma_buffer_size}")
        hdr = struct.pack("<II", off, len(payload))
        self._ioctl(IOCTL_SOCKET_DMA_WRITE, hdr + payload, 0)

    def read_dma_buffer(self, length: int, offset: int = 0) -> bytes:
        n = int(length)
        off = int(offset)
        if n <= 0:
            return b""
        if off < 0 or off + n > self.dma_buffer_size:
            raise ValueError(f"DMA read out of bounds: offset={off}, len={n}, cap={self.dma_buffer_size}")
        hdr = struct.pack("<II", off, n)
        return self._ioctl(IOCTL_SOCKET_DMA_READ, hdr, n)

    def restore_pci_config_after_multiboot(self) -> None:
        self._ioctl(IOCTL_SOCKET_RESTORE_PCI_CFG, b"", 0)
        self._info = self.get_info()

    def close(self) -> None:
        if getattr(self, "_handle", None):
            try:
                self._k32.CloseHandle(self._handle)
            finally:
                self._handle = None

    def __enter__(self) -> Win32PcieBar0DmaTransport:
        return self

    def __exit__(self, *_args: Any) -> None:
        self.close()


class LinuxVfioPcieTransport:
    """Pure-userspace Linux VFIO-PCI (Type1 IOMMU) BAR0 + DMA transport.

    Requires the device to be bound to ``vfio-pci`` and read/write permissions on
    ``/dev/vfio/vfio`` and ``/dev/vfio/<iommu_group>``. Zero custom kernel modules.
    """

    def __init__(
        self,
        pci_bdf: str,
        *,
        dma_buffer_size: int = 4 * 1024 * 1024,
        iova_base: int = 0x1000_0000,
    ) -> None:
        if os.name == "nt":
            raise RuntimeError("LinuxVfioPcieTransport is only supported on Linux")
        import fcntl  # POSIX only

        self._fcntl = fcntl
        self._bdf = _normalize_pci_bdf(pci_bdf)
        self._container_fd: int | None = None
        self._group_fd: int | None = None
        self._device_fd: int | None = None
        self._bar0_mm: mmap.mmap | None = None
        self._dma_mm: mmap.mmap | None = None
        self._dma_mapped = False
        self._dma_size = int(dma_buffer_size)
        self._iova_base = int(iova_base)
        self._cfg_offset = 0
        self._cfg_snapshot = b""

        try:
            group_link = os.readlink(f"/sys/bus/pci/devices/{self._bdf}/iommu_group")
            group_num = os.path.basename(group_link)
            self._container_fd = os.open("/dev/vfio/vfio", os.O_RDWR)
            if fcntl.ioctl(self._container_fd, VFIO_GET_API_VERSION) != VFIO_API_VERSION:
                raise RuntimeError("Unsupported VFIO API version")
            if fcntl.ioctl(self._container_fd, VFIO_CHECK_EXTENSION, VFIO_TYPE1_IOMMU) != 1:
                raise RuntimeError("VFIO Type1 IOMMU extension unavailable")

            self._group_fd = os.open(f"/dev/vfio/{group_num}", os.O_RDWR)
            gstat = VfioGroupStatus(argsz=ctypes.sizeof(VfioGroupStatus))
            fcntl.ioctl(self._group_fd, VFIO_GROUP_GET_STATUS, gstat)
            if not (gstat.flags & VFIO_GROUP_FLAGS_VIABLE):
                raise RuntimeError(f"VFIO group {group_num} is not viable (bind all group devices to vfio-pci)")

            c_fd_buf = ctypes.c_int(self._container_fd)
            fcntl.ioctl(self._group_fd, VFIO_GROUP_SET_CONTAINER, c_fd_buf)
            fcntl.ioctl(self._container_fd, VFIO_SET_IOMMU, VFIO_TYPE1_IOMMU)

            bdf_bytes = self._bdf.encode("ascii") + b"\0"
            self._device_fd = fcntl.ioctl(self._group_fd, VFIO_GROUP_GET_DEVICE_FD, bytearray(bdf_bytes))

            bar0_info = VfioRegionInfo(argsz=ctypes.sizeof(VfioRegionInfo), index=VFIO_PCI_BAR0_REGION_INDEX)
            fcntl.ioctl(self._device_fd, VFIO_DEVICE_GET_REGION_INFO, bar0_info)
            self._bar0_bytes = int(bar0_info.size)
            self._bar0_mm = mmap.mmap(
                self._device_fd,
                self._bar0_bytes,
                flags=mmap.MAP_SHARED,
                prot=mmap.PROT_READ | mmap.PROT_WRITE,
                offset=int(bar0_info.offset),
            )

            cfg_info = VfioRegionInfo(argsz=ctypes.sizeof(VfioRegionInfo), index=VFIO_PCI_CONFIG_REGION_INDEX)
            fcntl.ioctl(self._device_fd, VFIO_DEVICE_GET_REGION_INFO, cfg_info)
            self._cfg_offset = int(cfg_info.offset)
            self._cfg_snapshot = os.pread(self._device_fd, 64, self._cfg_offset)
            # Ensure Memory Space (bit 1) + Bus Master (bit 2) are enabled.
            cmd = struct.unpack_from("<H", self._cfg_snapshot, 0x04)[0]
            if (cmd & 0x0006) != 0x0006:
                os.pwrite(self._device_fd, struct.pack("<H", cmd | 0x0006), self._cfg_offset + 0x04)
                self._cfg_snapshot = os.pread(self._device_fd, 64, self._cfg_offset)

            self._dma_mm = mmap.mmap(-1, self._dma_size, flags=mmap.MAP_PRIVATE | mmap.MAP_ANONYMOUS)
            dma_arr = (ctypes.c_char * self._dma_size).from_buffer(self._dma_mm)
            dma_map = VfioIommuType1DmaMap(
                argsz=ctypes.sizeof(VfioIommuType1DmaMap),
                flags=VFIO_DMA_MAP_FLAG_READ | VFIO_DMA_MAP_FLAG_WRITE,
                vaddr=ctypes.addressof(dma_arr),
                iova=self._iova_base,
                size=self._dma_size,
            )
            fcntl.ioctl(self._container_fd, VFIO_IOMMU_MAP_DMA, dma_map)
            self._dma_mapped = True
            self._info = self.get_info()
        except Exception:
            self.close()
            raise

    def get_info(self) -> dict[str, int]:
        assert self._device_fd is not None
        ven_dev = struct.unpack("<I", os.pread(self._device_fd, 4, self._cfg_offset))[0]
        pci_cmd = struct.unpack("<H", os.pread(self._device_fd, 2, self._cfg_offset + 0x04))[0]
        return {
            "bar0_bytes": self._bar0_bytes,
            "dma_buf_bytes": self._dma_size,
            "dma_phys_addr": self._iova_base,
            "vendor_device_id": ven_dev,
            "pci_command": pci_cmd,
        }

    @property
    def dma_phys_addr(self) -> int:
        return self._iova_base

    @property
    def dma_buffer_size(self) -> int:
        return self._dma_size

    def read32(self, addr: int) -> int:
        assert self._bar0_mm is not None
        off = int(addr)
        if off < 0 or (off & 3) != 0 or off + 4 > self._bar0_bytes:
            raise ValueError(f"Invalid BAR0 offset 0x{off:X}")
        return struct.unpack_from("<I", self._bar0_mm, off)[0]

    def write32(self, addr: int, value: int) -> None:
        assert self._bar0_mm is not None
        off = int(addr)
        if off < 0 or (off & 3) != 0 or off + 4 > self._bar0_bytes:
            raise ValueError(f"Invalid BAR0 offset 0x{off:X}")
        struct.pack_into("<I", self._bar0_mm, off, int(value) & 0xFFFFFFFF)

    def bar0_batch(self, ops: Sequence[tuple[int, int, int, int]]) -> list[int]:
        out: list[int] = []
        for op, off, val, mask in ops:
            if op == SOCK_OP_READ32:
                out.append(self.read32(off))
            elif op == SOCK_OP_WRITE32:
                self.write32(off, val)
                out.append(int(val) & 0xFFFFFFFF)
            else:
                raise ValueError(f"Unsupported BAR0 op {op}")
        return out

    def write_dma_buffer(self, data: bytes | bytearray | memoryview, offset: int = 0) -> None:
        assert self._dma_mm is not None
        payload = bytes(data)
        off = int(offset)
        if off < 0 or off + len(payload) > self._dma_size:
            raise ValueError(f"DMA write out of bounds: offset={off}, len={len(payload)}, cap={self._dma_size}")
        self._dma_mm[off : off + len(payload)] = payload

    def read_dma_buffer(self, length: int, offset: int = 0) -> bytes:
        assert self._dma_mm is not None
        n = int(length)
        off = int(offset)
        if n <= 0:
            return b""
        if off < 0 or off + n > self._dma_size:
            raise ValueError(f"DMA read out of bounds: offset={off}, len={n}, cap={self._dma_size}")
        return bytes(self._dma_mm[off : off + n])

    def restore_pci_config_after_multiboot(self) -> None:
        assert self._device_fd is not None
        if len(self._cfg_snapshot) >= 0x24:
            # Restore BAR0..BAR5, cache line/latency, then Command register (MEM+BME).
            os.pwrite(self._device_fd, self._cfg_snapshot[0x10:0x28], self._cfg_offset + 0x10)
            cmd = struct.unpack_from("<H", self._cfg_snapshot, 0x04)[0] | 0x0006
            os.pwrite(self._device_fd, struct.pack("<H", cmd), self._cfg_offset + 0x04)
        self._info = self.get_info()

    def close(self) -> None:
        if getattr(self, "_dma_mapped", False) and self._container_fd is not None:
            try:
                unmap = VfioIommuType1DmaUnmap(
                    argsz=ctypes.sizeof(VfioIommuType1DmaUnmap),
                    flags=0,
                    iova=self._iova_base,
                    size=self._dma_size,
                )
                self._fcntl.ioctl(self._container_fd, VFIO_IOMMU_UNMAP_DMA, unmap)
            except OSError:
                pass
            self._dma_mapped = False
        for attr in ("_dma_mm", "_bar0_mm"):
            mm = getattr(self, attr, None)
            if mm is not None:
                try:
                    mm.close()
                finally:
                    setattr(self, attr, None)
        for attr in ("_device_fd", "_group_fd", "_container_fd"):
            fd = getattr(self, attr, None)
            if fd is not None:
                try:
                    os.close(fd)
                finally:
                    setattr(self, attr, None)

    def __enter__(self) -> LinuxVfioPcieTransport:
        return self

    def __exit__(self, *_args: Any) -> None:
        self.close()


class LinuxSysfsBar0Transport:
    """Lightweight Linux sysfs ``resource0`` BAR0-only transport (no DMA).

    Useful for pure-PCIe BPI flashing, ICAPE2 MultiBoot, and CSR telemetry on
    Linux hosts without IOMMU/VFIO configured.
    """

    def __init__(self, pci_bdf: str) -> None:
        if os.name == "nt":
            raise RuntimeError("LinuxSysfsBar0Transport is only supported on Linux")
        self._bdf = _normalize_pci_bdf(pci_bdf)
        self._base = f"/sys/bus/pci/devices/{self._bdf}"
        self._res_fd: int | None = None
        self._bar0_mm: mmap.mmap | None = None
        self._cfg_snapshot = b""
        try:
            res_path = f"{self._base}/resource0"
            self._res_fd = os.open(res_path, os.O_RDWR | os.O_SYNC)
            self._bar0_bytes = os.fstat(self._res_fd).st_size
            self._bar0_mm = mmap.mmap(self._res_fd, self._bar0_bytes, flags=mmap.MAP_SHARED, prot=mmap.PROT_READ | mmap.PROT_WRITE)
            with open(f"{self._base}/config", "r+b", buffering=0) as cfgf:
                self._cfg_snapshot = cfgf.read(64)
                cmd = struct.unpack_from("<H", self._cfg_snapshot, 0x04)[0]
                if (cmd & 0x0002) == 0:
                    cfgf.seek(0x04)
                    cfgf.write(struct.pack("<H", cmd | 0x0002))
            self._info = self.get_info()
        except Exception:
            self.close()
            raise

    def get_info(self) -> dict[str, int]:
        with open(f"{self._base}/config", "rb", buffering=0) as cfgf:
            hdr = cfgf.read(8)
        ven_dev = struct.unpack_from("<I", hdr, 0)[0]
        pci_cmd = struct.unpack_from("<H", hdr, 4)[0]
        return {
            "bar0_bytes": self._bar0_bytes,
            "dma_buf_bytes": 0,
            "dma_phys_addr": 0,
            "vendor_device_id": ven_dev,
            "pci_command": pci_cmd,
        }

    @property
    def dma_phys_addr(self) -> int:
        return 0

    @property
    def dma_buffer_size(self) -> int:
        return 0

    def read32(self, addr: int) -> int:
        assert self._bar0_mm is not None
        off = int(addr)
        if off < 0 or (off & 3) != 0 or off + 4 > self._bar0_bytes:
            raise ValueError(f"Invalid BAR0 offset 0x{off:X}")
        return struct.unpack_from("<I", self._bar0_mm, off)[0]

    def write32(self, addr: int, value: int) -> None:
        assert self._bar0_mm is not None
        off = int(addr)
        if off < 0 or (off & 3) != 0 or off + 4 > self._bar0_bytes:
            raise ValueError(f"Invalid BAR0 offset 0x{off:X}")
        struct.pack_into("<I", self._bar0_mm, off, int(value) & 0xFFFFFFFF)

    def bar0_batch(self, ops: Sequence[tuple[int, int, int, int]]) -> list[int]:
        out: list[int] = []
        for op, off, val, _mask in ops:
            if op == SOCK_OP_READ32:
                out.append(self.read32(off))
            elif op == SOCK_OP_WRITE32:
                self.write32(off, val)
                out.append(int(val) & 0xFFFFFFFF)
            else:
                raise ValueError(f"Unsupported BAR0 op {op}")
        return out

    def write_dma_buffer(self, data: bytes | bytearray | memoryview, offset: int = 0) -> None:
        raise NotImplementedError("DMA requires LinuxVfioPcieTransport (--backend vfio)")

    def read_dma_buffer(self, length: int, offset: int = 0) -> bytes:
        raise NotImplementedError("DMA requires LinuxVfioPcieTransport (--backend vfio)")

    def restore_pci_config_after_multiboot(self) -> None:
        if len(self._cfg_snapshot) >= 0x28:
            with open(f"{self._base}/config", "r+b", buffering=0) as cfgf:
                cfgf.seek(0x10)
                cfgf.write(self._cfg_snapshot[0x10:0x28])
                cfgf.seek(0x04)
                cmd = struct.unpack_from("<H", self._cfg_snapshot, 0x04)[0] | 0x0002
                cfgf.write(struct.pack("<H", cmd))
        self._info = self.get_info()

    def close(self) -> None:
        if getattr(self, "_bar0_mm", None) is not None:
            try:
                self._bar0_mm.close()
            finally:
                self._bar0_mm = None
        if getattr(self, "_res_fd", None) is not None:
            try:
                os.close(self._res_fd)
            finally:
                self._res_fd = None

    def __enter__(self) -> LinuxSysfsBar0Transport:
        return self

    def __exit__(self, *_args: Any) -> None:
        self.close()


class MockPcieTransport:
    """In-memory BAR0 + DMA buffer fake for offline host testing."""

    def __init__(
        self,
        *,
        bar0_bytes: int = 4096,
        dma_buffer_size: int = 1024 * 1024,
        dma_phys_addr: int = 0x1000_0000,
        vendor_device_id: int = 0x7028_10EE,
        pci_command: int = 0x0006,
    ) -> None:
        self._bar0 = bytearray(int(bar0_bytes))
        self._dma = bytearray(int(dma_buffer_size))
        self._dma_phys_addr = int(dma_phys_addr)
        self._vendor_device_id = int(vendor_device_id)
        self._pci_command = int(pci_command)
        self.closed = False
        self.restored_count = 0

    def get_info(self) -> dict[str, int]:
        return {
            "bar0_bytes": len(self._bar0),
            "dma_buf_bytes": len(self._dma),
            "dma_phys_addr": self._dma_phys_addr,
            "vendor_device_id": self._vendor_device_id,
            "pci_command": self._pci_command,
        }

    @property
    def dma_phys_addr(self) -> int:
        return self._dma_phys_addr

    @property
    def dma_buffer_size(self) -> int:
        return len(self._dma)

    def read32(self, addr: int) -> int:
        off = int(addr)
        if off < 0 or (off & 3) != 0 or off + 4 > len(self._bar0):
            raise ValueError(f"Invalid BAR0 offset 0x{off:X}")
        return struct.unpack_from("<I", self._bar0, off)[0]

    def write32(self, addr: int, value: int) -> None:
        off = int(addr)
        if off < 0 or (off & 3) != 0 or off + 4 > len(self._bar0):
            raise ValueError(f"Invalid BAR0 offset 0x{off:X}")
        struct.pack_into("<I", self._bar0, off, int(value) & 0xFFFFFFFF)

    def bar0_batch(self, ops: Sequence[tuple[int, int, int, int]]) -> list[int]:
        out: list[int] = []
        for op, off, val, _mask in ops:
            if op == SOCK_OP_READ32:
                out.append(self.read32(off))
            elif op == SOCK_OP_WRITE32:
                self.write32(off, val)
                out.append(int(val) & 0xFFFFFFFF)
            else:
                raise ValueError(f"Unsupported BAR0 op {op}")
        return out

    def write_dma_buffer(self, data: bytes | bytearray | memoryview, offset: int = 0) -> None:
        payload = bytes(data)
        off = int(offset)
        if off < 0 or off + len(payload) > len(self._dma):
            raise ValueError(f"DMA write out of bounds: offset={off}, len={len(payload)}, cap={len(self._dma)}")
        self._dma[off : off + len(payload)] = payload

    def read_dma_buffer(self, length: int, offset: int = 0) -> bytes:
        n = int(length)
        off = int(offset)
        if n <= 0:
            return b""
        if off < 0 or off + n > len(self._dma):
            raise ValueError(f"DMA read out of bounds: offset={off}, len={n}, cap={len(self._dma)}")
        return bytes(self._dma[off : off + n])

    def restore_pci_config_after_multiboot(self) -> None:
        self.restored_count += 1

    def close(self) -> None:
        self.closed = True

    def __enter__(self) -> MockPcieTransport:
        return self

    def __exit__(self, *_args: Any) -> None:
        self.close()


def create_pcie_transport(
    device: str | None = None,
    *,
    backend: str = "auto",
    dma_buffer_size: int = 4 * 1024 * 1024,
    iova_base: int = 0x1000_0000,
) -> Any:
    """Open the requested PCIe transport backend (``auto`` selects ``win32`` or ``vfio``)."""
    mode = str(backend).strip().lower()
    if mode == "auto":
        mode = "win32" if os.name == "nt" else "vfio"
    if mode == "win32":
        return Win32PcieBar0DmaTransport(device or DEFAULT_WIN32_DEVICE_PATH)
    if mode == "vfio":
        if not device:
            raise ValueError("Linux VFIO backend requires --device <pci-bdf> (e.g. 0000:01:00.0)")
        return LinuxVfioPcieTransport(device, dma_buffer_size=dma_buffer_size, iova_base=iova_base)
    if mode == "sysfs":
        if not device:
            raise ValueError("Linux sysfs backend requires --device <pci-bdf> (e.g. 0000:01:00.0)")
        return LinuxSysfsBar0Transport(device)
    raise ValueError(f"Unknown transport backend {backend!r} (expected auto, win32, vfio, or sysfs)")
