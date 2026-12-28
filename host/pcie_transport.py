#!/usr/bin/env python3
"""Vendor-neutral Win32 KMDF PCIe BAR0/DMA transport interface for OpenXC7 Compute Socket.

Override the default device node path via the ``OPENXC7_SOCKET_DEVICE`` environment
variable or the ``--device`` CLI option on each host utility.
"""
from __future__ import annotations

from collections.abc import Sequence
import ctypes
from ctypes import wintypes
import os
import struct

DEFAULT_WIN32_DEVICE_PATH = os.environ.get("OPENXC7_SOCKET_DEVICE", r"\\.\OpenXC7Socket0")
SOCK_OP_READ32 = 0
SOCK_OP_WRITE32 = 1
SOCK_MAX_BAR0_BATCH = 2048

IOCTL_SOCKET_GET_INFO = (0x8000 << 16) | (0x800 << 2)
IOCTL_SOCKET_BAR0_BATCH = (0x8000 << 16) | (0x801 << 2)
IOCTL_SOCKET_DMA_WRITE = (0x8000 << 16) | (0x802 << 2)
IOCTL_SOCKET_DMA_READ = (0x8000 << 16) | (0x803 << 2)
IOCTL_SOCKET_RESTORE_PCI_CFG = (0x8000 << 16) | (0x804 << 2)


class Win32PcieBar0DmaTransport:
    """Self-contained Windows KMDF PCIe BAR0 MMIO + 64-bit CommonBuffer DMA transport."""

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
