#!/usr/bin/env bash
set -euo pipefail

FWDIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CC="${RV_CC:-riscv64-unknown-elf-gcc}"
OBJCOPY="${RV_OBJCOPY:-riscv64-unknown-elf-objcopy}"
OBJDUMP="${RV_OBJDUMP:-riscv64-unknown-elf-objdump}"
SIZE="${RV_SIZE:-riscv64-unknown-elf-size}"

"$CC" -march=rv32im -mabi=ilp32 -mstrict-align -Os -Wall -Wextra -Werror \
    -nostdlib -ffreestanding -Wl,-T,"$FWDIR/link.ld" \
    -Wl,--no-warn-rwx-segments \
    "$FWDIR/start.S" "$FWDIR/main.c" -o "$FWDIR/fw.elf"

"$OBJCOPY" -O binary "$FWDIR/fw.elf" "$FWDIR/fw.bin"
"$OBJDUMP" -d "$FWDIR/fw.elf" > "$FWDIR/fw.dis"
"$SIZE" "$FWDIR/fw.elf"

python3 - "$FWDIR/fw.bin" "$FWDIR/fw_512b.hex" <<'PYEOF'
import sys
from pathlib import Path

bin_path = Path(sys.argv[1])
hex_path = Path(sys.argv[2])
data = bin_path.read_bytes()
max_bytes = 0x2000
if len(data) > max_bytes:
    raise SystemExit(f"ERROR: firmware size {len(data)} exceeds {max_bytes} bytes!")

total_lines = 512  # match shell_bfm MEM_DEPTH=512 (32 KiB)
padded = data + b"\x00" * (total_lines * 64 - len(data))
lines = []
for i in range(total_lines):
    chunk = padded[i*64:(i+1)*64]
    # Little-endian 64B chunk -> byte 63 is MSB [511:504], byte 0 is LSB [7:0]
    lines.append(chunk[::-1].hex())
hex_path.write_text("\n".join(lines) + "\n", encoding="ascii")
print(f"Generated {hex_path}: fw_bytes={len(data)}, lines={len(lines)}")
PYEOF

# Compute exact expected checksum independently
python3 - <<'PYEOF'
import struct

def rotl32(x, r):
    return ((x << r) | (x >> (32 - r))) & 0xFFFFFFFF

buf = bytearray(256)
for i in range(64):
    buf[i] = (i * 37 + 0x5A) & 0xFF
for i in range(32):
    struct.pack_into("<H", buf, 0x40 + 2*i, (0xA100 + i * 0x0111) & 0xFFFF)
for i in range(16):
    struct.pack_into("<I", buf, 0x80 + 4*i, (0x52320000 ^ (i * 0x01030507)) & 0xFFFFFFFF)
for i in range(16):
    struct.pack_into("<I", buf, 0xC0 + 4*i, (0x11223344 + i * 0x04030201) & 0xFFFFFFFF)
for i in range(16):
    buf[0xC0 + 4*i + 1] = (0xE0 ^ i) & 0xFF
    struct.pack_into("<H", buf, 0xC0 + 4*i + 2, (0xBEE0 + i) & 0xFFFF)

mem_digest = 0x9E3779B9
for i in range(64):
    w = struct.unpack_from("<I", buf, 4*i)[0]
    mem_digest = (rotl32(mem_digest ^ w, 5) + 0x7F4A7C15) & 0xFFFFFFFF

ma, mb, md = 0x00012345, 0x00006789, 0x00000137
prod = (ma * mb) & 0xFFFFFFFF
quot = prod // md
rem  = prod % md
mb_val = 0x12345678
checksum = (0xC0DE5632 ^ mb_val ^ mem_digest ^ prod ^ quot ^ rem) & 0xFFFFFFFF
print(f"EXPECTED_MEM_DIGEST=0x{mem_digest:08X}")
print(f"EXPECTED_PROD=0x{prod:08X} QUOT=0x{quot:08X} REM=0x{rem:08X}")
print(f"EXPECTED_CHECKSUM=0x{checksum:08X}")
PYEOF
