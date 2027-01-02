#!/usr/bin/env python3
"""Open-source Xilinx 7-series Partial Reconfiguration image generator & validator.

Subcommands:
  validate-window   Verify a chipdb tile-grid rectangle (x0,y0,x1,y1) excludes
                    forbidden infrastructure tiles and shares zero frame columns
                    with any tile outside the window.
  merge-fasm        Merge harness.fasm + window.fasm while enforcing strict tile
                    ownership and preserving static HCLK routing/BUFG tracks.
  gen-partial       Generate a UG470-compliant ICAPE2 partial configuration
                    stream from harness.frames and merged.frames with 0-bit
                    out-of-window diff enforcement, blank-column zero-fill,
                    2-frame FDRI pipeline flush, CRC32C check, and forbidden
                    command auditing.
  gen-readback-pkt  Emit minimal UG470 ICAP readback packet sequences for IDCODE
                    and/or STAT register inspection (MVE Gate 1).
"""
from __future__ import annotations

import argparse
from collections import Counter
import json
from pathlib import Path
import re
import struct
import sys
from typing import Any

DEFAULT_TILEGRID = Path("/prjxray-db/kintex7/xc7k480t/tilegrid.json")
DEFAULT_IDCODE = 0x03751093  # xc7k480t
WORDS_PER_FRAME = 101
# Xilinx 7-series FDRI pipeline depth is 1 frame (101 words).
# Mid-row (where COL_MAX+1 holds live static tiles), 1 zero flush frame commits
# COL_MAX/last_minor without overwriting COL_MAX+1/minor=0 (matching prjxray
# configuration.cc add_padding(1)); 2 zero frames are only for row boundaries.
FLUSH_FRAMES = 1
FLUSH_WORDS = FLUSH_FRAMES * WORDS_PER_FRAME  # 101

# UG470 Type-1 / Type-2 packet opcodes and register indices
OP_NOP = 0
OP_RD = 1
OP_WR = 2

REG_CRC = 0x00
REG_FAR = 0x01
REG_FDRI = 0x02
REG_FDRO = 0x03
REG_CMD = 0x04
REG_CTL0 = 0x05
REG_STAT = 0x07
REG_COR0 = 0x09
REG_IDCODE = 0x0C
REG_COR1 = 0x0E
REG_WBSTAR = 0x10
REG_TIMER = 0x11
REG_CTL1 = 0x18

CMD_WCFG = 0x00000001
CMD_LFRM = 0x00000003
CMD_START = 0x00000005
CMD_RCRC = 0x00000007
CMD_AGHIGH = 0x00000008
CMD_GRESTORE = 0x0000000A
CMD_SHUTDOWN = 0x0000000B
CMD_DESYNC = 0x0000000D
CMD_IPROG = 0x0000000F

WORD_DUMMY = 0xFFFFFFFF
WORD_SYNC = 0xAA995566
WORD_NOOP = 0x20000000

FORBIDDEN_TILE_PREFIXES = ("CFG_CENTER", "CLK_BUFG", "PCIE_", "GTP", "GTX")
FORBIDDEN_CMDS = {
    CMD_LFRM: "LFRM",
    CMD_START: "START",
    CMD_AGHIGH: "AGHIGH",
    CMD_GRESTORE: "GRESTORE",
    CMD_SHUTDOWN: "SHUTDOWN",
    CMD_IPROG: "IPROG",
}
FORBIDDEN_WRITE_REGS = {
    REG_CTL0: "CTL0",
    REG_COR0: "COR0",
    REG_COR1: "COR1",
    REG_WBSTAR: "WBSTAR",
    REG_TIMER: "TIMER",
    REG_CTL1: "CTL1",
}

DEFAULT_HCLK_LEAF_RE = re.compile(
    r"^HCLK_[A-Z0-9_]+\.(?:HCLK_LEAF_CLK_B_(?:TOP|BOT)\d+|ENABLE_BUFFER)\.HCLK_CK_BUFHCLK(\d+)$"
)
_BITREV8 = bytes(int(f"{b:08b}"[::-1], 2) for b in range(256))


def _make_crc_tables() -> tuple[list[int], list[list[int]]]:
    """Build Xilinx 7-series CRC32C lookup tables (matches host/pcie_update_and_boot.py)."""
    poly = 0x82F63B78
    tbl8: list[int] = []
    for b0 in range(256):
        c = b0
        for _ in range(8):
            c = (c >> 1) ^ poly if (c & 1) else (c >> 1)
        tbl8.append(c)
    tbl5: list[list[int]] = []
    for r5 in range(32):
        row: list[int] = []
        for x in range(32):
            c = x ^ r5
            for _ in range(5):
                c = (c >> 1) ^ poly if (c & 1) else (c >> 1)
            row.append(c)
        tbl5.append(row)
    return tbl8, tbl5


_CRC_TBL8, _CRC_TBL5 = _make_crc_tables()


def crc32c_word(crc: int, reg: int, val: int) -> int:
    c = crc ^ (val & 0xFFFFFFFF)
    tbl8 = _CRC_TBL8
    c = tbl8[c & 0xFF] ^ (c >> 8)
    c = tbl8[c & 0xFF] ^ (c >> 8)
    c = tbl8[c & 0xFF] ^ (c >> 8)
    c = tbl8[c & 0xFF] ^ (c >> 8)
    return _CRC_TBL5[reg & 0x1F][c & 0x1F] ^ (c >> 5)


def walk_xilinx_bitstream_crc(raw_payload: bytes) -> tuple[int, list[tuple[int, int, int]]]:
    """Walk Xilinx 7-series config stream, computing CRC32C and reporting all CRC writes."""
    sync_pos = raw_payload.find(b"\xaa\x99\x55\x66")
    if sync_pos < 0:
        raise ValueError("Missing 0xAA995566 sync word")
    p = sync_pos + 4
    n = len(raw_payload)
    crc = 0
    last_reg = 0
    crc_checks: list[tuple[int, int, int]] = []
    tbl8 = _CRC_TBL8
    tbl5 = _CRC_TBL5

    while p + 4 <= n:
        w = struct.unpack_from(">I", raw_payload, p)[0]
        p += 4
        if w == WORD_NOOP:
            continue
        t = (w >> 29) & 7
        op = (w >> 27) & 3
        if t == 1:
            reg = (w >> 13) & 0x1F
            cnt = w & 0x7FF
            last_reg = reg
            if op == OP_WR:
                t5_r = tbl5[reg]
                for k in range(cnt):
                    val = struct.unpack_from(">I", raw_payload, p + 4 * k)[0]
                    if reg == REG_CMD and val == CMD_RCRC:
                        crc = 0
                    elif reg == REG_CRC:
                        crc_checks.append(((p + 4 * k) // 4, val, crc))
                    else:
                        c = crc ^ val
                        c = tbl8[c & 0xFF] ^ (c >> 8)
                        c = tbl8[c & 0xFF] ^ (c >> 8)
                        c = tbl8[c & 0xFF] ^ (c >> 8)
                        c = tbl8[c & 0xFF] ^ (c >> 8)
                        crc = t5_r[c & 0x1F] ^ (c >> 5)
                p += 4 * cnt
        elif t == 2:
            cnt = w & 0x7FFFFFF
            if op == OP_WR:
                t5_r = tbl5[last_reg]
                vals = struct.unpack_from(f">{cnt}I", raw_payload, p)
                c = crc
                for val in vals:
                    c ^= val
                    c = tbl8[c & 0xFF] ^ (c >> 8)
                    c = tbl8[c & 0xFF] ^ (c >> 8)
                    c = tbl8[c & 0xFF] ^ (c >> 8)
                    c = tbl8[c & 0xFF] ^ (c >> 8)
                    c = t5_r[c & 0x1F] ^ (c >> 5)
                crc = c
                p += 4 * cnt
        else:
            raise ValueError(f"Unexpected packet header 0x{w:08X} at word {(p - 4) // 4}")
    return crc, crc_checks


def type1_hdr(op: int, reg: int, count: int) -> int:
    if not (0 <= count <= 0x7FF):
        raise ValueError(f"Type-1 word count out of range: {count}")
    return (1 << 29) | ((op & 0x3) << 27) | ((reg & 0x1F) << 13) | (count & 0x7FF)


def type2_hdr(op: int, count: int) -> int:
    if not (0 <= count <= 0x07FFFFFF):
        raise ValueError(f"Type-2 word count out of range: {count}")
    return (2 << 29) | ((op & 0x3) << 27) | (count & 0x07FFFFFF)


def make_far(bt: int, half: int, row: int, col: int, minor: int = 0) -> int:
    return (
        ((bt & 0x7) << 23)
        | ((half & 0x1) << 22)
        | ((row & 0x1F) << 17)
        | ((col & 0x3FF) << 7)
        | (minor & 0x7F)
    )


def parse_far(far: int) -> tuple[int, int, int, int, int]:
    bt = (far >> 23) & 0x7
    half = (far >> 22) & 0x1
    row = (far >> 17) & 0x1F
    col = (far >> 7) & 0x3FF
    minor = far & 0x7F
    return (bt, half, row, col, minor)


def parse_window(spec: str) -> tuple[int, int, int, int]:
    parts = [p.strip() for p in spec.split(",")]
    if len(parts) != 4:
        raise ValueError(f"Expected window 'x0,y0,x1,y1', got {spec!r}")
    x0, y0, x1, y1 = (int(p) for p in parts)
    if x0 < 0 or y0 < 0 or x0 > x1 or y0 > y1:
        raise ValueError(f"Invalid window bounds: ({x0},{y0},{x1},{y1})")
    return (x0, y0, x1, y1)


def bitrev_word_bytes(w: int) -> int:
    raw = struct.pack(">I", w & 0xFFFFFFFF)
    return struct.unpack(">I", raw.translate(_BITREV8))[0]


def words_to_bytes(words: list[int], bitrev: bool = False) -> bytes:
    if bitrev:
        words = [bitrev_word_bytes(w) for w in words]
    return struct.pack(f">{len(words)}I", *words)


def load_idcode(part_yaml: Path | None, fallback_idcode: int) -> int:
    if part_yaml is not None and part_yaml.is_file():
        text = part_yaml.read_text(encoding="utf-8")
        m = re.search(r"^\s*idcode\s*:\s*(0x[0-9a-fA-F]+|\d+)", text, re.MULTILINE)
        if m:
            return int(m.group(1), 0)
    return fallback_idcode


def load_tilegrid(path: Path) -> dict[str, dict[str, Any]]:
    return json.loads(path.read_text(encoding="utf-8"))


def is_forbidden_tile_type(tile_type: str) -> bool:
    return any(tile_type.startswith(p) for p in FORBIDDEN_TILE_PREFIXES)


def analyze_window(
    tilegrid: dict[str, dict[str, Any]],
    window: tuple[int, int, int, int],
    *,
    allow_bt1: bool = False,
    allow_dsp: bool = False,
) -> dict[str, Any]:
    """Validate chipdb tile-grid rectangle and compute owned frame columns."""
    x0, y0, x1, y1 = window
    in_tiles: dict[str, dict[str, Any]] = {}
    forbidden_hits: list[dict[str, Any]] = []
    dsp_hits: list[str] = []
    win_cols: dict[tuple[int, int, int, int], int] = {}
    col_outside: dict[tuple[int, int, int, int], list[str]] = {}

    # Pass 1: find all tiles inside the window and their frame columns.
    for tname, info in tilegrid.items():
        gx = int(info["grid_x"])
        gy = int(info["grid_y"])
        ttype = str(info.get("type", ""))
        if x0 <= gx <= x1 and y0 <= gy <= y1:
            in_tiles[tname] = info
            if is_forbidden_tile_type(ttype):
                forbidden_hits.append({"tile": tname, "type": ttype, "grid_x": gx, "grid_y": gy})
            if ttype.startswith("DSP"):
                dsp_hits.append(tname)
            for seg in info.get("bits", {}).values():
                ba = int(seg["baseaddr"], 16)
                bt, half, row, col, _minor = parse_far(ba)
                frames = int(seg.get("frames", 0))
                if frames <= 0:
                    continue
                key = (bt, half, row, col)
                prev = win_cols.get(key, 0)
                if frames > prev:
                    win_cols[key] = frames

    # Pass 2: verify zero frame-column sharing with any tile outside the window.
    for tname, info in tilegrid.items():
        gx = int(info["grid_x"])
        gy = int(info["grid_y"])
        if x0 <= gx <= x1 and y0 <= gy <= y1:
            continue
        for seg in info.get("bits", {}).values():
            ba = int(seg["baseaddr"], 16)
            bt, half, row, col, _minor = parse_far(ba)
            key = (bt, half, row, col)
            if key in win_cols:
                col_outside.setdefault(key, []).append(tname)

    bt1_cols = [k for k in sorted(win_cols) if k[0] == 1]
    type_counts = dict(sorted(Counter(str(v.get("type", "")) for v in in_tiles.values()).items()))
    total_frames = sum(win_cols.values())
    errors: list[str] = []

    if not in_tiles:
        errors.append(f"Window {window} contains zero tiles")
    if forbidden_hits:
        sample = ", ".join(f"{h['tile']}({h['type']}@{h['grid_x']},{h['grid_y']})" for h in forbidden_hits[:8])
        errors.append(f"Window {window} contains {len(forbidden_hits)} forbidden tile(s): {sample}")
    if col_outside:
        sample = ", ".join(f"{k}:{len(v)} outside (e.g. {v[0]})" for k, v in sorted(col_outside.items())[:8])
        errors.append(f"Window {window} shares frame column(s) with outside tiles: {sample}")
    if bt1_cols and not allow_bt1:
        errors.append(f"Window {window} contains BT=1 BRAM content columns: {bt1_cols}")
    if dsp_hits and not allow_dsp:
        errors.append(f"Window {window} contains {len(dsp_hits)} DSP tile(s): {dsp_hits[:6]}")

    return {
        "valid": len(errors) == 0,
        "errors": errors,
        "window": list(window),
        "tile_count": len(in_tiles),
        "tile_names": sorted(in_tiles.keys()),
        "tile_type_counts": type_counts,
        "columns": [
            {"bt": k[0], "half": k[1], "row": k[2], "col": k[3], "frames": win_cols[k]}
            for k in sorted(win_cols)
        ],
        "bt1_column_count": len(bt1_cols),
        "dsp_tile_count": len(dsp_hits),
        "total_frames": total_frames,
        "payload_bytes": total_frames * WORDS_PER_FRAME * 4,
        "shared_columns": {str(k): sorted(v) for k, v in sorted(col_outside.items())},
        "forbidden_hits": forbidden_hits,
    }


def _fasm_feature_tile(line: str) -> str | None:
    s = line.strip()
    if not s or s.startswith("#"):
        return None
    if "." not in s:
        raise ValueError(f"Malformed FASM feature line (missing '.'): {s!r}")
    return s.split(".", 1)[0]


def merge_fasm_text(
    harness_lines: list[str],
    window_lines: list[str],
    win_tiles: set[str],
    *,
    allowed_hclk_re: re.Pattern[str] = DEFAULT_HCLK_LEAF_RE,
    comp_clk_tracks: set[int] | None = None,
    window_only: bool = False,
) -> tuple[list[str], dict[str, int]]:
    """Merge harness.fasm and window.fasm with strict ownership and static-HCLK protection."""
    harness_hclk_by_tile: dict[str, set[str]] = {}
    kept_static: list[str] = []
    kept_static_hclk: list[str] = []
    dropped_win_non_hclk = 0

    for raw in harness_lines:
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        tile = _fasm_feature_tile(s)
        assert tile is not None
        if tile in win_tiles:
            if tile.startswith("HCLK"):
                harness_hclk_by_tile.setdefault(tile, set()).add(s)
                kept_static_hclk.append(s)
            else:
                dropped_win_non_hclk += 1
        else:
            kept_static.append(s)

    seen_out = set(kept_static) | set(kept_static_hclk)
    added_win_non_hclk: list[str] = []
    added_win_hclk: list[str] = []
    unchanged_win_hclk = 0

    for raw in window_lines:
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        tile = _fasm_feature_tile(s)
        assert tile is not None
        if tile not in win_tiles:
            raise ValueError(f"window.fasm touches tile outside PR window: {tile!r} (line: {s!r})")
        if tile.startswith("HCLK"):
            static_set = harness_hclk_by_tile.get(tile, set())
            if s in static_set:
                unchanged_win_hclk += 1
                continue
            m = allowed_hclk_re.match(s)
            if not m:
                raise ValueError(
                    f"window.fasm modifies disallowed HCLK feature outside comp_clk leaves: {s!r}"
                )
            if comp_clk_tracks is not None and m.lastindex and m.lastindex >= 1:
                track = int(m.group(1))
                if track not in comp_clk_tracks:
                    raise ValueError(
                        f"window.fasm modifies HCLK BUFHCLK track {track} not in allowed comp_clk tracks "
                        f"{sorted(comp_clk_tracks)}: {s!r}"
                    )
            if s not in seen_out:
                seen_out.add(s)
                added_win_hclk.append(s)
        else:
            if s not in seen_out:
                seen_out.add(s)
                added_win_non_hclk.append(s)

    merged = (
        kept_static_hclk + added_win_non_hclk + added_win_hclk
        if window_only
        else kept_static + kept_static_hclk + added_win_non_hclk + added_win_hclk
    )
    stats = {
        "window_only": int(window_only),
        "static_kept": 0 if window_only else len(kept_static),
        "static_hclk_preserved": len(kept_static_hclk),
        "window_non_hclk_dropped_from_harness": dropped_win_non_hclk,
        "window_non_hclk_added": len(added_win_non_hclk),
        "window_hclk_unchanged": unchanged_win_hclk,
        "window_hclk_leaves_added": len(added_win_hclk),
        "merged_total": len(merged),
    }
    return merged, stats


def parse_frames_file(path: Path) -> dict[int, list[int]]:
    frames: dict[int, list[int]] = {}
    with open(path, "r", encoding="utf-8") as f:
        for lineno, line in enumerate(f, 1):
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            parts = s.split()
            if len(parts) != 2:
                raise ValueError(f"{path}:{lineno}: expected '<addr> <w0,...,w100>', got {s!r}")
            addr = int(parts[0], 16)
            words = [int(x, 16) & 0xFFFFFFFF for x in parts[1].split(",")]
            if len(words) != WORDS_PER_FRAME:
                raise ValueError(
                    f"{path}:{lineno}: expected {WORDS_PER_FRAME} words for 0x{addr:08X}, got {len(words)}"
                )
            frames[addr] = words
    return frames


def group_contiguous_segments(
    columns: list[dict[str, int]],
) -> list[tuple[int, int, int, list[tuple[int, int]]]]:
    """Group column specs into contiguous (bt, half, row, [(col, n_frames), ...]) segments."""
    ordered = sorted(
        ((int(c["bt"]), int(c["half"]), int(c["row"]), int(c["col"]), int(c["frames"])) for c in columns),
        key=lambda x: (x[0], x[1], x[2], x[3]),
    )
    segs: list[tuple[int, int, int, list[tuple[int, int]]]] = []
    for bt, half, row, col, n_frames in ordered:
        if (
            segs
            and segs[-1][0] == bt
            and segs[-1][1] == half
            and segs[-1][2] == row
            and segs[-1][3][-1][0] + 1 == col
        ):
            segs[-1][3].append((col, n_frames))
        else:
            segs.append((bt, half, row, [(col, n_frames)]))
    return segs


def audit_partial_words(
    words: list[int],
    allowed_cols: set[tuple[int, int, int, int]],
) -> dict[str, Any]:
    """Statically parse generated ICAP word stream and verify UG470 safety invariants."""
    n = len(words)
    i = 0
    synced = False
    last_reg = 0
    seen_far: list[int] = []
    cmd_writes: list[int] = []
    crc_writes = 0
    fdri_segments = 0

    while i < n:
        w = words[i]
        i += 1
        if not synced:
            if w == WORD_SYNC:
                synced = True
            continue
        if w == WORD_NOOP:
            continue
        t = (w >> 29) & 0x7
        op = (w >> 27) & 0x3
        if t == 1:
            reg = (w >> 13) & 0x1F
            cnt = w & 0x7FF
            last_reg = reg
            if op == OP_WR:
                if reg in FORBIDDEN_WRITE_REGS:
                    raise AssertionError(
                        f"Forbidden register write {FORBIDDEN_WRITE_REGS[reg]} (reg=0x{reg:02X}) at word {i - 1}"
                    )
                for k in range(cnt):
                    val = words[i + k]
                    if reg == REG_CMD:
                        cmd_writes.append(val)
                        if val in FORBIDDEN_CMDS:
                            raise AssertionError(
                                f"Forbidden CMD {FORBIDDEN_CMDS[val]} (0x{val:02X}) at word {i + k}"
                            )
                        if val == CMD_DESYNC:
                            synced = False
                    elif reg == REG_FAR:
                        bt, half, row, col, minor = parse_far(val)
                        if (bt, half, row, col) not in allowed_cols:
                            raise AssertionError(
                                f"FAR 0x{val:08X} ({bt},{half},{row},{col},m={minor}) outside whitelisted columns"
                            )
                        seen_far.append(val)
                    elif reg == REG_CRC:
                        crc_writes += 1
                i += cnt
        elif t == 2:
            cnt = w & 0x07FFFFFF
            if op == OP_WR:
                if last_reg in FORBIDDEN_WRITE_REGS:
                    raise AssertionError(
                        f"Forbidden Type-2 register write {FORBIDDEN_WRITE_REGS[last_reg]} at word {i - 1}"
                    )
                if last_reg == REG_FDRI:
                    fdri_segments += 1
                i += cnt
        else:
            raise AssertionError(f"Unexpected packet header 0x{w:08X} at word {i - 1}")

    raw_bytes = words_to_bytes(words)
    _end_crc, crc_checks = walk_xilinx_bitstream_crc(raw_bytes)
    if not crc_checks:
        raise AssertionError("Partial bitstream missing CRC32C check packet")
    for widx, written, expected in crc_checks:
        if written != expected:
            raise AssertionError(
                f"CRC32C mismatch at word {widx}: written=0x{written:08X} != expected=0x{expected:08X}"
            )

    return {
        "word_count": n,
        "byte_count": n * 4,
        "far_starts": [f"0x{x:08X}" for x in seen_far],
        "fdri_segments": fdri_segments,
        "cmd_writes": [f"0x{x:08X}" for x in cmd_writes],
        "crc_checks": [
            {"word_idx": widx, "crc": f"0x{written:08X}", "matched": written == expected}
            for widx, written, expected in crc_checks
        ],
    }


def _emit_partial_stream_from_allowed(
    source_frames: dict[int, list[int]],
    columns: list[dict[str, int]],
    allowed_cols: set[tuple[int, int, int, int]],
    *,
    idcode: int = DEFAULT_IDCODE,
) -> tuple[list[int], dict[str, Any]]:
    """Emit UG470 partial ICAP words from frames covering allowed PR window columns."""
    zero_frame = [0] * WORDS_PER_FRAME
    merged_frames = source_frames

    words: list[int] = []
    # Preamble: 8x Dummy, Sync, NOOP
    words.extend([WORD_DUMMY] * 8)
    words.append(WORD_SYNC)
    words.append(WORD_NOOP)

    # RCRC resets CRC32C accumulator
    words.append(type1_hdr(OP_WR, REG_CMD, 1))
    words.append(CMD_RCRC)
    words.extend([WORD_NOOP] * 2)

    # IDCODE verification write
    words.append(type1_hdr(OP_WR, REG_IDCODE, 1))
    words.append(idcode & 0xFFFFFFFF)

    segs = group_contiguous_segments(columns)
    total_real_frames = 0
    total_blank_frames = 0
    total_flush_words = 0

    for bt, half, row, col_list in segs:
        far_start = make_far(bt, half, row, col_list[0][0], 0)
        seg_words: list[int] = []
        for col, n_frames in col_list:
            for minor in range(n_frames):
                addr = make_far(bt, half, row, col, minor)
                if addr in merged_frames:
                    seg_words.extend(merged_frames[addr])
                else:
                    seg_words.extend(zero_frame)
                    total_blank_frames += 1
                total_real_frames += 1
        # Xilinx 7-series mid-row 1-frame FDRI pipeline flush (101 zero words)
        seg_words.extend([0] * FLUSH_WORDS)
        total_flush_words += FLUSH_WORDS

        words.append(type1_hdr(OP_WR, REG_CMD, 1))
        words.append(CMD_WCFG)
        words.append(type1_hdr(OP_WR, REG_FAR, 1))
        words.append(far_start)
        words.append(type1_hdr(OP_WR, REG_FDRI, 0))
        words.append(type2_hdr(OP_WR, len(seg_words)))
        words.extend(seg_words)

    # Compute exact Xilinx 7-series CRC32C over the packet stream and append CRC write
    crc_placeholder_idx = len(words) + 1
    words.append(type1_hdr(OP_WR, REG_CRC, 1))
    words.append(0x00000000)
    tmp_bytes = words_to_bytes(words)
    _end_crc, checks = walk_xilinx_bitstream_crc(tmp_bytes)
    if len(checks) != 1 or checks[0][0] != crc_placeholder_idx:
        raise RuntimeError(f"Internal CRC walk mismatch: {checks} vs expected idx {crc_placeholder_idx}")
    words[crc_placeholder_idx] = checks[0][2]

    # DESYNC + 16 NOOPs
    words.append(type1_hdr(OP_WR, REG_CMD, 1))
    words.append(CMD_DESYNC)
    words.extend([WORD_NOOP] * 16)

    audit = audit_partial_words(words, allowed_cols)
    audit.update(
        {
            "idcode": f"0x{idcode:08X}",
            "segment_count": len(segs),
            "total_frames": total_real_frames,
            "blank_zero_filled_frames": total_blank_frames,
            "flush_words_total": total_flush_words,
            "outside_diff_frames": 0,
        }
    )
    return words, audit


def _allowed_window_sets(columns: list[dict[str, int]]) -> tuple[set[tuple[int, int, int, int]], set[int]]:
    allowed_cols: set[tuple[int, int, int, int]] = set()
    allowed_addrs: set[int] = set()
    for c in columns:
        bt, half, row, col, n_frames = int(c["bt"]), int(c["half"]), int(c["row"]), int(c["col"]), int(c["frames"])
        allowed_cols.add((bt, half, row, col))
        for minor in range(n_frames):
            allowed_addrs.add(make_far(bt, half, row, col, minor))
    return allowed_cols, allowed_addrs


def build_partial_stream(
    harness_frames: dict[int, list[int]],
    merged_frames: dict[int, list[int]],
    columns: list[dict[str, int]],
    *,
    idcode: int = DEFAULT_IDCODE,
) -> tuple[list[int], dict[str, Any]]:
    """Build UG470 partial ICAP word stream with strict out-of-window zero-diff enforcement."""
    zero_frame = [0] * WORDS_PER_FRAME
    allowed_cols, allowed_addrs = _allowed_window_sets(columns)
    all_addrs = set(harness_frames.keys()) | set(merged_frames.keys())
    outside_diffs: list[int] = []
    for addr in sorted(all_addrs):
        if addr in allowed_addrs:
            continue
        if harness_frames.get(addr, zero_frame) != merged_frames.get(addr, zero_frame):
            outside_diffs.append(addr)
    if outside_diffs:
        sample = ", ".join(f"0x{a:08X}{parse_far(a)}" for a in outside_diffs[:8])
        raise ValueError(
            f"Out-of-window frame diff detected on {len(outside_diffs)} frame(s): {sample}"
        )
    return _emit_partial_stream_from_allowed(merged_frames, columns, allowed_cols, idcode=idcode)


def build_partial_stream_from_window_frames(
    window_frames: dict[int, list[int]],
    columns: list[dict[str, int]],
    *,
    idcode: int = DEFAULT_IDCODE,
) -> tuple[list[int], dict[str, Any]]:
    """Build UG470 partial ICAP word stream from sparse window-only frames (fast path)."""
    allowed_cols, allowed_addrs = _allowed_window_sets(columns)
    outside_nz = [
        addr for addr in sorted(window_frames.keys())
        if addr not in allowed_addrs and any(window_frames[addr])
    ]
    if outside_nz:
        sample = ", ".join(f"0x{a:08X}{parse_far(a)}" for a in outside_nz[:8])
        raise ValueError(
            f"Non-zero out-of-window frame(s) in window_frames ({len(outside_nz)}): {sample}"
        )
    words, audit = _emit_partial_stream_from_allowed(window_frames, columns, allowed_cols, idcode=idcode)
    audit["mode"] = "window_frames_sparse"
    return words, audit


def build_readback_packet(reg: str) -> list[int]:
    """Build minimal UG470 ICAP readback command packet(s) for IDCODE and/or STAT."""
    reg_map = {"idcode": REG_IDCODE, "stat": REG_STAT}
    if reg == "both":
        targets = [REG_IDCODE, REG_STAT]
    elif reg in reg_map:
        targets = [reg_map[reg]]
    else:
        raise ValueError(f"Unsupported readback register {reg!r} (expected idcode, stat, or both)")

    words: list[int] = [WORD_DUMMY, WORD_DUMMY, WORD_SYNC, WORD_NOOP]
    for r in targets:
        words.append(type1_hdr(OP_RD, r, 1))
        words.extend([WORD_NOOP, WORD_NOOP])
    return words


def cmd_validate_window(args: argparse.Namespace) -> int:
    window = parse_window(args.window)
    tg = load_tilegrid(args.tilegrid)
    report = analyze_window(tg, window, allow_bt1=args.allow_bt1, allow_dsp=args.allow_dsp)
    summary = {k: v for k, v in report.items() if k != "tile_names"}
    if args.out:
        args.out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps(summary, indent=2))
    return 0 if report["valid"] else 1


def cmd_merge_fasm(args: argparse.Namespace) -> int:
    window = parse_window(args.window)
    tg = load_tilegrid(args.tilegrid)
    report = analyze_window(tg, window, allow_bt1=args.allow_bt1, allow_dsp=args.allow_dsp)
    if not report["valid"]:
        raise ValueError(f"Invalid PR window: {'; '.join(report['errors'])}")
    hclk_re = re.compile(args.allowed_hclk_regex) if args.allowed_hclk_regex else DEFAULT_HCLK_LEAF_RE
    tracks = {int(x) for x in args.comp_clk_tracks.split(",") if x.strip()} if args.comp_clk_tracks else None
    harness_lines = args.harness.read_text(encoding="utf-8").splitlines()
    window_lines = args.window_fasm.read_text(encoding="utf-8").splitlines()
    merged, stats = merge_fasm_text(
        harness_lines,
        window_lines,
        set(report["tile_names"]),
        allowed_hclk_re=hclk_re,
        comp_clk_tracks=tracks,
        window_only=bool(args.window_only),
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text("\n".join(merged) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps(stats, indent=2))
    return 0


def cmd_gen_partial(args: argparse.Namespace) -> int:
    window = parse_window(args.window)
    tg = load_tilegrid(args.tilegrid)
    report = analyze_window(tg, window, allow_bt1=args.allow_bt1, allow_dsp=args.allow_dsp)
    if not report["valid"]:
        raise ValueError(f"Invalid PR window: {'; '.join(report['errors'])}")
    idcode = load_idcode(args.part_yaml, int(str(args.idcode), 0))
    if args.window_frames is not None:
        if args.harness_frames is not None or args.merged_frames is not None:
            raise ValueError("--window-frames cannot be combined with --harness-frames/--merged-frames")
        window_frames = parse_frames_file(args.window_frames)
        words, audit = build_partial_stream_from_window_frames(window_frames, report["columns"], idcode=idcode)
    else:
        if args.harness_frames is None or args.merged_frames is None:
            raise ValueError("Pass either --window-frames or both --harness-frames and --merged-frames")
        harness_frames = parse_frames_file(args.harness_frames)
        merged_frames = parse_frames_file(args.merged_frames)
        words, audit = build_partial_stream(harness_frames, merged_frames, report["columns"], idcode=idcode)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with open(args.out, "wb") as f:
        f.write(words_to_bytes(words, bitrev=args.bitrev))
    if args.meta:
        args.meta.write_text(json.dumps(audit, indent=2) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps(audit, indent=2))
    return 0



def normalize_netlist_cells(
    netlist: dict[str, Any],
    *,
    prefix: str = "u_compute_zone.",
    top: str | None = None,
) -> dict[str, Any]:
    """Rename Yosys '$flatten\\<prefix>*' cells to '<prefix>*' for nextpnr -o pr-cells."""
    modules = netlist.get("modules", {})
    if top is None:
        if len(modules) == 1:
            top = next(iter(modules))
        else:
            top_candidates = [
                mname for mname, mdata in modules.items()
                if str(mdata.get("attributes", {}).get("top", "")).strip("0") != ""
            ]
            if len(top_candidates) == 1:
                top = top_candidates[0]
            else:
                raise ValueError(f"Cannot auto-detect top module among {sorted(modules)}; pass --top")
    if top not in modules:
        raise KeyError(f"Top module '{top}' not found in netlist modules {sorted(modules)}")

    cells = modules[top].get("cells", {})
    flat_prefix = "$flatten\\" + prefix
    bare_scope = prefix.rstrip(".")
    new_cells: dict[str, Any] = {}
    renamed_count = 0
    already_prefixed_count = 0
    scopeinfo_count = 0

    for name, cdata in cells.items():
        if name.startswith(flat_prefix):
            new_name = prefix + name[len(flat_prefix):]
            if new_name in cells or new_name in new_cells:
                raise ValueError(f"Key collision while normalizing '{name}' -> '{new_name}'")
            new_cells[new_name] = cdata
            renamed_count += 1
        else:
            if name in new_cells:
                raise ValueError(f"Key collision while keeping '{name}'")
            new_cells[name] = cdata
            if name.startswith(prefix):
                already_prefixed_count += 1
            elif name == bare_scope and cdata.get("type") == "$scopeinfo":
                scopeinfo_count += 1

    modules[top]["cells"] = new_cells
    return {
        "top": top,
        "prefix": prefix,
        "renamed_count": renamed_count,
        "already_prefixed_count": already_prefixed_count,
        "total_matching_prefix": renamed_count + already_prefixed_count,
        "scopeinfo_count": scopeinfo_count,
    }


def cmd_normalize_netlist(args: argparse.Namespace) -> int:
    data = json.loads(args.in_json.read_text(encoding="utf-8"))
    summary = normalize_netlist_cells(data, prefix=args.prefix, top=args.top)
    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps(data, separators=(",", ":")) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps(summary, indent=2))
    return 0

def cmd_gen_readback_pkt(args: argparse.Namespace) -> int:
    words = build_readback_packet(args.reg)
    if args.format == "raw":
        data = words_to_bytes(words, bitrev=args.bitrev)
        if args.out:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            with open(args.out, "wb") as f:
                f.write(data)
        else:
            sys.stdout.buffer.write(data)
    elif args.format == "hex":
        out_words = [bitrev_word_bytes(w) for w in words] if args.bitrev else words
        txt = "\n".join(f"0x{w:08X}" for w in out_words) + "\n"
        if args.out:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(txt, encoding="utf-8", newline="\n")
        else:
            sys.stdout.write(txt)
    else:
        out_words = [bitrev_word_bytes(w) for w in words] if args.bitrev else words
        payload = json.dumps({"reg": args.reg, "bitrev": args.bitrev, "words": [f"0x{w:08X}" for w in out_words]}, indent=2) + "\n"
        if args.out:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(payload, encoding="utf-8", newline="\n")
        else:
            sys.stdout.write(payload)
    return 0




def _build_bit_to_port_map(
    hmod: dict[str, Any],
    block_ports: dict[str, dict[str, Any]],
    pr_prefix: str,
) -> tuple[dict[int, tuple[str, int, str]], dict[int, str]]:
    """Return (bit -> (port_name, bit_idx, dir)) for canonical harness crossing nets and clk bits."""
    bit_to_port: dict[int, tuple[str, int, str]] = {}
    bit_to_canon_name: dict[int, str] = {}
    netnames = hmod.get("netnames", {})

    # 1. Canonical kd_* netnames on the static <-> u_compute_zone boundary
    for nn, nv in netnames.items():
        bits = nv.get("bits", [])
        if nn == "kd_rst_n" and len(bits) == 1 and isinstance(bits[0], int) and "rst_n" in block_ports:
            bit_to_port[bits[0]] = ("rst_n", 0, block_ports["rst_n"]["direction"])
            bit_to_canon_name[bits[0]] = nn
            continue
        if not nn.startswith("kd_"):
            continue
        stem = nn[3:]
        matched_port = None
        for pfx in ("i_", "o_"):
            cand = pfx + stem
            if cand in block_ports:
                matched_port = cand
                break
        if matched_port is None:
            continue
        pinfo = block_ports[matched_port]
        pdir = pinfo["direction"]
        if len(bits) != len(pinfo.get("bits", [])):
            raise ValueError(
                f"Harness net '{nn}' width {len(bits)} != block port '{matched_port}' width {len(pinfo.get('bits', []))}"
            )
        for idx, b in enumerate(bits):
            if isinstance(b, int):
                bit_to_port[b] = (matched_port, idx, pdir)
                bit_to_canon_name[b] = f"{nn}[{idx}]" if len(bits) > 1 else nn

    # 2. Identify the exact clock net bit driving u_compute_zone sequential cells (C/CLK)
    clk_bits: set[int] = set()
    for cn, cv in hmod.get("cells", {}).items():
        if not cn.startswith(pr_prefix):
            continue
        ct = cv.get("type", "")
        if ct in ("FDRE", "FDSE", "FDCE", "FDPE", "FDRE_1", "RAMB36E1", "RAMB18E1", "RAM32M", "RAM64M", "DSP48E1"):
            conns = cv.get("connections", {})
            for pin in ("C", "CLK", "WCLK", "CLKARDCLK", "CLKBWRCLK"):
                for b in conns.get(pin, []):
                    if isinstance(b, int):
                        clk_bits.add(b)
    if len(clk_bits) > 1:
        raise ValueError(f"Expected single clock net driving '{pr_prefix}' cells, found bits {sorted(clk_bits)}")
    if len(clk_bits) == 1 and "clk" in block_ports:
        cb = next(iter(clk_bits))
        bit_to_port[cb] = ("clk", 0, block_ports["clk"]["direction"])
        bit_to_canon_name[cb] = "comp_clk"
    elif "u_compute_zone.clk" in netnames and "clk" in block_ports:
        cb_list = [b for b in netnames["u_compute_zone.clk"].get("bits", []) if isinstance(b, int)]
        if len(cb_list) == 1:
            bit_to_port[cb_list[0]] = ("clk", 0, block_ports["clk"]["direction"])
            bit_to_canon_name[cb_list[0]] = "comp_clk"

    return bit_to_port, bit_to_canon_name


def _resolve_iface_net_to_bit(
    iface_net: str,
    hmod: dict[str, Any],
    bit_to_port: dict[int, tuple[str, int, str]],
) -> tuple[int | None, tuple[str, int, str] | None]:
    """Resolve a nextpnr pr_interface net name back to its harness netlist bit and optional port."""
    netnames = hmod.get("netnames", {})
    nv = netnames.get(iface_net)
    if nv is not None:
        bits = nv.get("bits", [])
        if len(bits) == 1 and isinstance(bits[0], int):
            return bits[0], bit_to_port.get(bits[0])
    # Fallback: nextpnr sometimes formats bus bits as `name[idx]`
    if iface_net.endswith("]") and "[" in iface_net:
        base, rest = iface_net.rsplit("[", 1)
        idx_s = rest[:-1]
        if idx_s.isdigit():
            nv_b = netnames.get(base)
            if nv_b is not None:
                idx = int(idx_s)
                bits = nv_b.get("bits", [])
                if 0 <= idx < len(bits) and isinstance(bits[idx], int):
                    return bits[idx], bit_to_port.get(bits[idx])
    # Fallback: cell output name (e.g. from phys_opt __p0ffrepN)
    if iface_net in hmod.get("cells", {}):
        conns = hmod["cells"][iface_net].get("connections", {})
        for op in ("Q", "O"):
            bs = conns.get(op, [])
            if len(bs) == 1 and isinstance(bs[0], int):
                return bs[0], bit_to_port.get(bs[0])
    return None, None


def build_window_netlist(
    block_data: dict[str, Any],
    harness_data: dict[str, Any],
    iface_lines: list[str],
    window_map: dict[str, Any],
    *,
    pr_prefix: str = "u_compute_zone.",
    block_top: str = "compute_kernel_top",
    harness_top: str = "ypcb_pcie_x8_dual_ddr3_socket_top",
) -> tuple[dict[str, Any], list[str], dict[str, Any]]:
    """Build a standalone window netlist JSON (with pinned PARTPIN_IN/OUT) and pr_reserve.txt list."""
    import copy

    w_wires = window_map["wires"]
    w_nodes = window_map["nodes"]

    if block_top not in block_data.get("modules", {}):
        raise KeyError(f"Block top module '{block_top}' not found in {sorted(block_data.get('modules', {}))}")
    if harness_top not in harness_data.get("modules", {}):
        raise KeyError(f"Harness top module '{harness_top}' not found in {sorted(harness_data.get('modules', {}))}")

    out_data = copy.deepcopy(block_data)
    bmod = out_data["modules"][block_top]
    block_ports = bmod.get("ports", {})
    block_cells = bmod.get("cells", {})
    hmod = harness_data["modules"][harness_top]

    # Identify port bits actually connected to at least one cell inside block_json
    used_bits: set[int] = set()
    for cv in block_cells.values():
        for bs in cv.get("connections", {}).values():
            for b in bs:
                if isinstance(b, int):
                    used_bits.add(b)

    bit_to_port, bit_to_canon = _build_bit_to_port_map(hmod, block_ports, pr_prefix)

    # Parse all interface crossings and map tile/wire -> window_map node
    parsed_ifaces: list[dict[str, Any]] = []
    reserved_bels: set[str] = set()
    reentry_count = 0

    for raw_ln in iface_lines:
        ln = raw_ln.strip()
        if not ln or ln.startswith("#"):
            continue
        parts = ln.split("\t")
        if len(parts) < 3:
            parts = ln.split()
        if len(parts) < 3:
            raise ValueError(f"Malformed pr_interface line: {raw_ln!r}")
        net_name, cls, tile_wire = parts[0], parts[1], parts[2]
        if cls not in ("in", "out", "reentry", "reexit"):
            raise ValueError(f"Unknown pr_interface class '{cls}' in line: {raw_ln!r}")
        canon_node = w_wires.get(tile_wire)
        if canon_node is None:
            raise KeyError(f"Interface wire '{tile_wire}' (net '{net_name}') not found in window_map['wires']")
        node_info = w_nodes[canon_node]
        bel_in = node_info["in"]
        bel_out = node_info["out"]
        if cls == "reentry":
            reentry_count += 1
            reserved_bels.add(bel_in)
            continue
        hbit, pkey = _resolve_iface_net_to_bit(net_name, hmod, bit_to_port)
        if cls == "reexit" and not (pkey is not None and pkey[2] == "output"):
            reentry_count += 1
            reserved_bels.add(bel_in)
            continue
        is_canon_name = False
        if hbit is not None and hbit in bit_to_canon:
            cn_expect = bit_to_canon[hbit]
            is_canon_name = (net_name == cn_expect) or (cn_expect == "comp_clk" and "clk" in net_name)
        parsed_ifaces.append({
            "net": net_name,
            "cls": cls,
            "tile_wire": tile_wire,
            "canon_node": canon_node,
            "bel_in": bel_in,
            "bel_out": bel_out,
            "hbit": hbit,
            "pkey": pkey,
            "is_canon_name": is_canon_name,
        })

    grouped: dict[tuple[str, int], list[dict[str, Any]]] = {}
    unmatched: list[dict[str, Any]] = []
    for ent in parsed_ifaces:
        pkey = ent["pkey"]
        if pkey is None:
            unmatched.append(ent)
            continue
        port_name, idx, pdir = pkey
        valid_cls = ("in",) if pdir == "input" else ("out", "reexit")
        if ent["cls"] not in valid_cls:
            reserved_bels.add(ent["bel_in"])
            continue
        grouped.setdefault((port_name, idx), []).append(ent)

    pinned_bels: set[str] = set()
    pinned_records: list[dict[str, Any]] = []
    used_port_bits_total = 0
    const_output_bits_pinned = 0
    extra_output_crossings_pinned = 0
    output_reexit_pinned = 0
    unused_port_bits_skipped = 0
    duplicate_crossings_reserved = 0

    for port_name, pinfo in sorted(block_ports.items()):
        pdir = pinfo["direction"]
        pbits = pinfo.get("bits", [])
        if pdir not in ("input", "output"):
            raise ValueError(f"Unsupported port direction '{pdir}' on '{port_name}'")
        for idx, b in enumerate(pbits):
            cands = grouped.get((port_name, idx), [])
            is_const_out = (pdir == "output") and (b in ("0", "1")) and bool(cands)
            is_used = (isinstance(b, int) and (b in used_bits)) or is_const_out
            if not is_used:
                unused_port_bits_skipped += 1
                for c in cands:
                    reserved_bels.add(c["bel_in"])
                continue
            used_port_bits_total += 1
            if is_const_out:
                const_output_bits_pinned += 1
            if not cands:
                raise ValueError(
                    f"Used block port '{port_name}[{idx}]' ({pdir}) has no valid '{'in' if pdir == 'input' else 'out'}' "
                    f"crossing in pr_interface!"
                )
            cands_sorted = sorted(
                cands,
                key=lambda e: (0 if e["is_canon_name"] else 1, 0 if e["cls"] != "reexit" else 1, e["net"], e["tile_wire"]),
            )
            if pdir == "input":
                chosen = cands_sorted[0]
                bel = chosen["bel_in"]
                if bel in pinned_bels:
                    raise ValueError(f"BEL '{bel}' pinned twice while mapping '{port_name}[{idx}]'")
                pinned_bels.add(bel)
                cname = f"partpin_in_{port_name}_{idx}"
                block_cells[cname] = {
                    "type": "PARTPIN_IN",
                    "port_directions": {"O": "output"},
                    "connections": {"O": [b]},
                    "attributes": {"BEL": bel},
                }
                pinned_records.append({
                    "port": port_name,
                    "idx": idx,
                    "dir": pdir,
                    "cls": chosen["cls"],
                    "bel": bel,
                    "net": chosen["net"],
                    "tile_wire": chosen["tile_wire"],
                    "canon_node": chosen["canon_node"],
                })
                for extra in cands_sorted[1:]:
                    reserved_bels.add(extra["bel_in"])
                    duplicate_crossings_reserved += 1
            else:
                # Output port: drive every unique canonical crossing node (both 'out' and output 'reexit')
                seen_nodes: set[str] = set()
                unique_cands: list[dict[str, Any]] = []
                for c in cands_sorted:
                    if c["canon_node"] in seen_nodes:
                        continue
                    seen_nodes.add(c["canon_node"])
                    unique_cands.append(c)
                for k, chosen in enumerate(unique_cands):
                    bel = chosen["bel_out"]
                    if bel in pinned_bels:
                        raise ValueError(f"BEL '{bel}' pinned twice while mapping '{port_name}[{idx}]'")
                    pinned_bels.add(bel)
                    cname = f"partpin_out_{port_name}_{idx}" if k == 0 else f"partpin_out_{port_name}_{idx}_{k}"
                    block_cells[cname] = {
                        "type": "PARTPIN_OUT",
                        "port_directions": {"I": "input"},
                        "connections": {"I": [b]},
                        "attributes": {"BEL": bel},
                    }
                    pinned_records.append({
                        "port": port_name,
                        "idx": idx,
                        "dir": pdir,
                        "cls": chosen["cls"],
                        "bel": bel,
                        "net": chosen["net"],
                        "tile_wire": chosen["tile_wire"],
                        "canon_node": chosen["canon_node"],
                    })
                    if k >= 1:
                        extra_output_crossings_pinned += 1
                    if chosen["cls"] == "reexit":
                        output_reexit_pinned += 1

    unmatched_reserved = 0
    for ent in unmatched:
        reserved_bels.add(ent["bel_in"])
        unmatched_reserved += 1

    # Exclude both PIN.<node> and POUT.<node> of any pinned canonical node so pr_window_reserve never collides
    pinned_nodes = {rec["canon_node"] for rec in pinned_records}
    pinned_node_in_out_bels: set[str] = set()
    for cn in pinned_nodes:
        ni = w_nodes[cn]
        pinned_node_in_out_bels.add(ni["in"])
        pinned_node_in_out_bels.add(ni["out"])
    final_reserved = sorted(bel for bel in reserved_bels if bel not in pinned_node_in_out_bels)

    bmod["ports"] = {}
    bmod.get("attributes", {}).pop("keep_hierarchy", None)
    for cv in block_cells.values():
        attrs = cv.get("attributes")
        if isinstance(attrs, dict):
            attrs.pop("keep_hierarchy", None)

    report = {
        "block_top": block_top,
        "harness_top": harness_top,
        "pr_prefix": pr_prefix,
        "iface_lines_total": len(parsed_ifaces) + reentry_count,
        "reentry_reexit_reserved": reentry_count,
        "used_port_bits_pinned": used_port_bits_total,
        "const_output_bits_pinned": const_output_bits_pinned,
        "extra_output_crossings_pinned": extra_output_crossings_pinned,
        "output_reexit_pinned": output_reexit_pinned,
        "unused_port_bits_skipped": unused_port_bits_skipped,
        "duplicate_crossings_reserved": duplicate_crossings_reserved,
        "unmatched_crossings_reserved": unmatched_reserved,
        "reserved_bels_count": len(final_reserved),
        "pinned": pinned_records,
    }
    return out_data, final_reserved, report


def cmd_build_window_netlist(args: argparse.Namespace) -> int:
    block_data = json.loads(args.block_json.read_text(encoding="utf-8"))
    harness_data = json.loads(args.harness_json.read_text(encoding="utf-8"))
    iface_lines = args.pr_interface.read_text(encoding="utf-8").splitlines()
    window_map = json.loads(args.window_map.read_text(encoding="utf-8"))

    out_data, reserved_bels, report = build_window_netlist(
        block_data,
        harness_data,
        iface_lines,
        window_map,
        pr_prefix=args.pr_prefix,
        block_top=args.block_top,
        harness_top=args.harness_top,
    )
    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps(out_data, separators=(",", ":")) + "\n", encoding="utf-8", newline="\n")
    args.out_reserve.parent.mkdir(parents=True, exist_ok=True)
    args.out_reserve.write_text(
        ("\n".join(reserved_bels) + "\n") if reserved_bels else "",
        encoding="utf-8",
        newline="\n",
    )
    if args.out_report:
        args.out_report.parent.mkdir(parents=True, exist_ok=True)
        args.out_report.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8", newline="\n")

    summary = {k: v for k, v in report.items() if k != "pinned"}
    print(json.dumps(summary, indent=2))
    return 0


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="Xilinx 7-series open-source Partial Reconfiguration image tool")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p_val = sub.add_parser("validate-window", help="Validate chipdb tile-grid PR window")
    p_val.add_argument("--window", required=True, help="x0,y0,x1,y1 in chipdb tile grid coords")
    p_val.add_argument("--tilegrid", type=Path, default=DEFAULT_TILEGRID)
    p_val.add_argument("--allow-bt1", action="store_true")
    p_val.add_argument("--allow-dsp", action="store_true")
    p_val.add_argument("--out", type=Path, default=None, help="Optional JSON report path")
    p_val.set_defaults(func=cmd_validate_window)

    p_mrg = sub.add_parser("merge-fasm", help="Merge harness.fasm + window.fasm with strict checks")
    p_mrg.add_argument("--window", required=True)
    p_mrg.add_argument("--tilegrid", type=Path, default=DEFAULT_TILEGRID)
    p_mrg.add_argument("--harness", type=Path, required=True)
    p_mrg.add_argument("--window-fasm", type=Path, required=True)
    p_mrg.add_argument("--out", type=Path, required=True)
    p_mrg.add_argument("--allowed-hclk-regex", default=None)
    p_mrg.add_argument("--comp-clk-tracks", default=None, help="Comma-separated allowed BUFHCLK track ints")
    p_mrg.add_argument("--allow-bt1", action="store_true")
    p_mrg.add_argument("--allow-dsp", action="store_true")
    p_mrg.add_argument("--window-only", action="store_true", help="Emit only window tiles (for fasm2frames --sparse)")
    p_mrg.set_defaults(func=cmd_merge_fasm)

    p_gen = sub.add_parser("gen-partial", help="Generate UG470 partial ICAP bitstream")
    p_gen.add_argument("--window", required=True)
    p_gen.add_argument("--tilegrid", type=Path, default=DEFAULT_TILEGRID)
    p_gen.add_argument("--harness-frames", type=Path, default=None)
    p_gen.add_argument("--merged-frames", type=Path, default=None)
    p_gen.add_argument("--window-frames", type=Path, default=None, help="Sparse window-only .frames from fasm2frames --sparse")
    p_gen.add_argument("--part-yaml", type=Path, default=None)
    p_gen.add_argument("--idcode", default=f"0x{DEFAULT_IDCODE:08X}")
    p_gen.add_argument("--bitrev", action="store_true", help="Emit byte-bit-reversed ICAP wire order")
    p_gen.add_argument("--allow-bt1", action="store_true")
    p_gen.add_argument("--allow-dsp", action="store_true")
    p_gen.add_argument("--out", type=Path, required=True)
    p_gen.add_argument("--meta", type=Path, default=None)
    p_gen.set_defaults(func=cmd_gen_partial)

    p_rd = sub.add_parser("gen-readback-pkt", help="Generate ICAP IDCODE/STAT readback packet")
    p_rd.add_argument("--reg", choices=("idcode", "stat", "both"), default="both")
    p_rd.add_argument("--format", choices=("raw", "hex", "json"), default="hex")
    p_rd.add_argument("--bitrev", action="store_true")
    p_rd.add_argument("--out", type=Path, default=None)
    p_rd.set_defaults(func=cmd_gen_readback_pkt)

    p_norm = sub.add_parser("normalize-netlist", help="Normalize Yosys $flatten\\<prefix>* cell names for nextpnr -o pr-cells")
    p_norm.add_argument("--in-json", type=Path, required=True)
    p_norm.add_argument("--out-json", type=Path, required=True)
    p_norm.add_argument("--prefix", default="u_compute_zone.")
    p_norm.add_argument("--top", default=None)
    p_norm.set_defaults(func=cmd_normalize_netlist)
    p_win = sub.add_parser("build-window-netlist", help="Build standalone window netlist JSON + pr_reserve.txt from pr_interface")
    p_win.add_argument("--block-json", type=Path, required=True)
    p_win.add_argument("--harness-json", type=Path, required=True)
    p_win.add_argument("--pr-interface", type=Path, required=True)
    p_win.add_argument("--window-map", type=Path, required=True)
    p_win.add_argument("--pr-prefix", default="u_compute_zone.")
    p_win.add_argument("--block-top", default="compute_kernel_top")
    p_win.add_argument("--harness-top", default="ypcb_pcie_x8_dual_ddr3_socket_top")
    p_win.add_argument("--out-json", type=Path, required=True)
    p_win.add_argument("--out-reserve", type=Path, required=True)
    p_win.add_argument("--out-report", type=Path, default=None)
    p_win.set_defaults(func=cmd_build_window_netlist)
    return ap


def main(argv: list[str] | None = None) -> int:
    ap = build_parser()
    args = ap.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
