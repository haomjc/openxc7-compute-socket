#!/usr/bin/env python3
"""Discover largest valid single-row and 2-row PR windows on xc7k480t.

Strictly excludes:
  - Forbidden tile prefixes: CFG_CENTER*, CLK_BUFG*, PCIE_BOT*, PCIE_TOP*,
    PCIE_*, GTX*, GTP*, CMT*, HCLK_IOI*, LIOB*, RIOB*, IOI*, HCLK_CMT*,
    MONITOR*, CLK_HROW*, IO_INT_INTERFACE*, HCLK_IOB*, BRKH_GTX*, BRKH_CMT*,
    BRKH_CLK*, R_TERM_INT_GTX*, HCLK_TERM_GTX*, TERM_CMT*.
  - Static shell active floorplan regions (SLICE coordinate boxes):
      CH0:           SLICE_X0..63,   Y20..139
      CH1:           SLICE_X0..63,   Y260..379
      DMA/PCIe/PIPE: SLICE_X88..189, Y165..290
      CSR:           SLICE_X49..87,  Y200..255
  - Any rectangle that shares ANY (bt, half, row, col) frame column with any
    tile outside the rectangle (both BT=0 and BT=1).
"""
from __future__ import annotations

import argparse
import json
import re
from collections import defaultdict
from pathlib import Path
from typing import Any

FORBIDDEN_PREFIXES = (
    "CFG_CENTER",
    "CLK_BUFG",
    "PCIE_BOT",
    "PCIE_TOP",
    "PCIE_",
    "GTX",
    "GTP",
    "CMT",
    "HCLK_IOI",
    "LIOB",
    "RIOB",
    "IOI",
    "HCLK_CMT",
    "MONITOR",
    "CLK_HROW",
    "IO_INT_INTERFACE",
    "HCLK_IOB",
    "BRKH_GTX",
    "BRKH_CMT",
    "BRKH_CLK",
    "R_TERM_INT_GTX",
    "HCLK_TERM_GTX",
    "TERM_CMT",
)

STATIC_SLICE_BOXES = {
    "CH0": (0, 20, 63, 139),
    "CH1": (0, 260, 63, 379),
    "DMA_PCIE_PIPE": (88, 165, 189, 290),
    "CSR": (49, 200, 87, 255),
}

# Reference kernel fit budgets (OpenTPU 16x16 exact DSP count from kernel.json;
# VexRiscv_Full budget is an explicit conservative estimate until synth completes).
KERNEL_BUDGETS = {
    "VexRiscv_Full": {
        "note": "Conservative RV32IM + caches estimate (no full-build report yet)",
        "min_luts": 6000,
        "min_ffs": 4000,
        "min_ramb36": 8,
        "min_dsp48": 4,
    },
    "OpenTPU_16x16": {
        "note": "16x16 systolic array = 256 DSP48E1 (from opentpu_mxu_16x16_v1/kernel.json)",
        "min_luts": 8000,
        "min_ffs": 12000,
        "min_ramb36": 8,
        "min_dsp48": 256,
    },
}

WORDS_PER_FRAME = 101
FLUSH_FRAMES = 1  # Live XC7K480T verified mid-row flush (prevents overwriting COL_MAX+1 minor=0)
SLICE_RE = re.compile(r"^SLICE_X(\d+)Y(\d+)$")
RAMB36_RE = re.compile(r"^RAMB36_X(\d+)Y(\d+)$")
DSP48_RE = re.compile(r"^DSP48_X(\d+)Y(\d+)$")


def parse_far(far: int) -> tuple[int, int, int, int, int]:
    bt = (far >> 23) & 0x7
    half = (far >> 22) & 0x1
    row = (far >> 17) & 0x1F
    col = (far >> 7) & 0x3FF
    minor = far & 0x7F
    return (bt, half, row, col, minor)


def is_forbidden(ttype: str) -> bool:
    return any(ttype.startswith(p) for p in FORBIDDEN_PREFIXES)


def build_indices(tg: dict[str, dict[str, Any]]) -> dict[str, Any]:
    tiles_by_gy: dict[int, list[tuple[str, dict[str, Any]]]] = defaultdict(list)
    row_gys: dict[tuple[int, int], set[int]] = defaultdict(set)
    row_crs: dict[tuple[int, int], set[str]] = defaultdict(set)
    frame_owners: dict[tuple[int, int, int, int], list[tuple[int, int, str]]] = defaultdict(list)
    all_gx: set[int] = set()

    static_blocked_gxy: dict[tuple[int, int], set[str]] = defaultdict(set)

    for tname, info in tg.items():
        gx = int(info["grid_x"])
        gy = int(info["grid_y"])
        all_gx.add(gx)
        tiles_by_gy[gy].append((tname, info))
        cr = info.get("clock_region", "")
        for seg in info.get("bits", {}).values():
            ba = int(seg["baseaddr"], 16)
            bt, hf, rw, cl, _ = parse_far(ba)
            frames = int(seg.get("frames", 0))
            if frames > 0:
                frame_owners[(bt, hf, rw, cl)].append((gx, gy, tname))
                row_gys[(hf, rw)].add(gy)
                if cr:
                    row_crs[(hf, rw)].add(cr)
        for sname in info.get("sites", {}):
            m = SLICE_RE.match(sname)
            if m:
                sx, sy = int(m.group(1)), int(m.group(2))
                for label, (x0, y0, x1, y1) in STATIC_SLICE_BOXES.items():
                    if x0 <= sx <= x1 and y0 <= sy <= y1:
                        static_blocked_gxy[(gx, gy)].add(label)

    row_spans: dict[tuple[int, int], tuple[int, int]] = {
        hr: (min(gys), max(gys)) for hr, gys in row_gys.items()
    }
    return {
        "tiles_by_gy": tiles_by_gy,
        "row_spans": row_spans,
        "row_crs": row_crs,
        "frame_owners": frame_owners,
        "static_blocked_gxy": static_blocked_gxy,
        "max_gx": max(all_gx),
    }


def eval_rectangle(
    idx: dict[str, Any],
    gx0: int,
    gy0: int,
    gx1: int,
    gy1: int,
) -> dict[str, Any] | None:
    """Validate and summarize a candidate [gx0,gx1] x [gy0,gy1] rectangle."""
    tiles_by_gy = idx["tiles_by_gy"]
    frame_owners = idx["frame_owners"]
    static_blocked = idx["static_blocked_gxy"]

    win_cols: dict[tuple[int, int, int, int], int] = {}
    slice_xs: list[int] = []
    slice_ys: list[int] = []
    n_slicel = 0
    n_slicem = 0
    n_ramb36 = 0
    n_dsp48 = 0
    ramb_xs: list[int] = []
    ramb_ys: list[int] = []
    dsp_xs: list[int] = []
    dsp_ys: list[int] = []
    crs: set[str] = set()
    n_tiles = 0

    for gy in range(gy0, gy1 + 1):
        for _tname, info in tiles_by_gy.get(gy, ()):
            gx = int(info["grid_x"])
            if not (gx0 <= gx <= gx1):
                continue
            ttype = str(info.get("type", ""))
            if is_forbidden(ttype):
                return None
            if (gx, gy) in static_blocked:
                return None
            n_tiles += 1
            cr = info.get("clock_region", "")
            if cr:
                crs.add(cr)
            for seg in info.get("bits", {}).values():
                ba = int(seg["baseaddr"], 16)
                bt, hf, rw, cl, _ = parse_far(ba)
                frames = int(seg.get("frames", 0))
                if frames > 0:
                    key = (bt, hf, rw, cl)
                    if frames > win_cols.get(key, 0):
                        win_cols[key] = frames
            for sname, stype in info.get("sites", {}).items():
                ms = SLICE_RE.match(sname)
                if ms:
                    slice_xs.append(int(ms.group(1)))
                    slice_ys.append(int(ms.group(2)))
                    if stype == "SLICEM":
                        n_slicem += 1
                    else:
                        n_slicel += 1
                    continue
                mr = RAMB36_RE.match(sname)
                if mr:
                    n_ramb36 += 1
                    ramb_xs.append(int(mr.group(1)))
                    ramb_ys.append(int(mr.group(2)))
                    continue
                md = DSP48_RE.match(sname)
                if md:
                    n_dsp48 += 1
                    dsp_xs.append(int(md.group(1)))
                    dsp_ys.append(int(md.group(2)))

    if n_tiles == 0 or not win_cols:
        return None

    # Pass 2: strictly zero shared frame columns with any outside tile (BT=0 and BT=1)
    for key in win_cols:
        for ogx, ogy, _ot in frame_owners[key]:
            if not (gx0 <= ogx <= gx1 and gy0 <= ogy <= gy1):
                return None

    # Verify per-(bt, half, row) column contiguity for firewall compatibility
    seg_cols: dict[tuple[int, int, int], list[int]] = defaultdict(list)
    seg_frames: dict[tuple[int, int, int], int] = defaultdict(int)
    for (bt, hf, rw, cl), nf in win_cols.items():
        seg_cols[(bt, hf, rw)].append(cl)
        seg_frames[(bt, hf, rw)] += nf
    for cols in seg_cols.values():
        cols.sort()
        if cols[-1] - cols[0] + 1 != len(cols):
            return None

    bt0_segs = sorted((hf, rw, min(cs), max(cs), seg_frames[(0, hf, rw)])
                      for (bt, hf, rw), cs in seg_cols.items() if bt == 0)
    bt1_segs = sorted((hf, rw, min(cs), max(cs), seg_frames[(1, hf, rw)])
                      for (bt, hf, rw), cs in seg_cols.items() if bt == 1)

    total_bt0_frames = sum(s[4] for s in bt0_segs)
    total_bt1_frames = sum(s[4] for s in bt1_segs)
    total_frames = total_bt0_frames + total_bt1_frames
    n_segs = len(bt0_segs) + len(bt1_segs)
    total_words = total_frames * WORDS_PER_FRAME + n_segs * (FLUSH_FRAMES * WORDS_PER_FRAME + 6) + 32
    est_kb = round(total_words * 4 / 1024.0, 2)

    n_slices = n_slicel + n_slicem
    n_luts = n_slices * 4
    n_ffs = n_slices * 8

    fits = {}
    for kname, bud in KERNEL_BUDGETS.items():
        fits[kname] = {
            "fits_all": (
                n_luts >= bud["min_luts"]
                and n_ffs >= bud["min_ffs"]
                and n_ramb36 >= bud["min_ramb36"]
                and n_dsp48 >= bud["min_dsp48"]
            ),
            "luts_margin": n_luts - bud["min_luts"],
            "ffs_margin": n_ffs - bud["min_ffs"],
            "ramb36_margin": n_ramb36 - bud["min_ramb36"],
            "dsp48_margin": n_dsp48 - bud["min_dsp48"],
        }

    return {
        "window_gx_gy": [gx0, gy0, gx1, gy1],
        "clock_regions": sorted(crs),
        "slice_bounds": {
            "x0": min(slice_xs) if slice_xs else None,
            "y0": min(slice_ys) if slice_ys else None,
            "x1": max(slice_xs) if slice_xs else None,
            "y1": max(slice_ys) if slice_ys else None,
        },
        "ramb36_bounds": (
            {"x0": min(ramb_xs), "y0": min(ramb_ys), "x1": max(ramb_xs), "y1": max(ramb_ys)}
            if ramb_xs else None
        ),
        "dsp48_bounds": (
            {"x0": min(dsp_xs), "y0": min(dsp_ys), "x1": max(dsp_xs), "y1": max(dsp_ys)}
            if dsp_xs else None
        ),
        "resources": {
            "tiles": n_tiles,
            "slices": n_slices,
            "slicel": n_slicel,
            "slicem": n_slicem,
            "lut6": n_luts,
            "ff": n_ffs,
            "ramb36e1": n_ramb36,
            "ramb18e1_equiv": n_ramb36 * 2,
            "dsp48e1": n_dsp48,
        },
        "frame_columns": {
            "bt0_segments": [
                {"half": s[0], "row": s[1], "col_min": s[2], "col_max": s[3], "frames": s[4]}
                for s in bt0_segs
            ],
            "bt1_segments": [
                {"half": s[0], "row": s[1], "col_min": s[2], "col_max": s[3], "frames": s[4]}
                for s in bt1_segs
            ],
            "bt0_frames": total_bt0_frames,
            "bt1_frames": total_bt1_frames,
            "total_frames": total_frames,
            "n_fdri_segments": n_segs,
            "est_partial_bit_kb": est_kb,
            "shared_outside_frame_columns": 0,
        },
        "fit_check": fits,
    }


def find_maximal_runs_for_y(idx: dict[str, Any], gy0: int, gy1: int) -> list[dict[str, Any]]:
    """Find maximal contiguous [gx0, gx1] ranges free of forbidden/static tiles,
    then shrink inward if needed so zero frame columns leak outside."""
    tiles_by_gy = idx["tiles_by_gy"]
    static_blocked = idx["static_blocked_gxy"]
    frame_owners = idx["frame_owners"]
    max_gx = idx["max_gx"]

    gx_ok = [True] * (max_gx + 1)
    gx_has_tile = [False] * (max_gx + 1)
    for gy in range(gy0, gy1 + 1):
        for _tn, info in tiles_by_gy.get(gy, ()):
            gx = int(info["grid_x"])
            gx_has_tile[gx] = True
            if is_forbidden(str(info.get("type", ""))) or (gx, gy) in static_blocked:
                gx_ok[gx] = False

    # Collect maximal runs where gx_ok is True and at least one tile exists
    runs: list[tuple[int, int]] = []
    cur_start: int | None = None
    for gx in range(max_gx + 1):
        if gx_ok[gx]:
            if cur_start is None:
                cur_start = gx
        else:
            if cur_start is not None:
                if any(gx_has_tile[x] for x in range(cur_start, gx)):
                    runs.append((cur_start, gx - 1))
                cur_start = None
    if cur_start is not None and any(gx_has_tile[x] for x in range(cur_start, max_gx + 1)):
        runs.append((cur_start, max_gx))

    # For each run, trim any gx whose frame column leaks outside [a, b] x [gy0, gy1]
    # (iteratively removing offending columns, then splitting into remaining clean runs).
    results: list[dict[str, Any]] = []
    for a, b in runs:
        allowed = set(range(a, b + 1))
        changed = True
        while changed and allowed:
            changed = False
            bad_gx: set[int] = set()
            for gy in range(gy0, gy1 + 1):
                for _tn, info in tiles_by_gy.get(gy, ()):
                    gx = int(info["grid_x"])
                    if gx not in allowed:
                        continue
                    for seg in info.get("bits", {}).values():
                        if int(seg.get("frames", 0)) <= 0:
                            continue
                        bt, hf, rw, cl, _ = parse_far(int(seg["baseaddr"], 16))
                        for ogx, ogy, _ot in frame_owners[(bt, hf, rw, cl)]:
                            if ogx not in allowed or not (gy0 <= ogy <= gy1):
                                bad_gx.add(gx)
                                break
            if bad_gx:
                allowed -= bad_gx
                changed = True

        # Split surviving allowed gx into contiguous sub-runs
        if not allowed:
            continue
        sorted_gx = sorted(allowed)
        s0 = sorted_gx[0]
        prev = s0
        sub_runs: list[tuple[int, int]] = []
        for x in sorted_gx[1:]:
            if x == prev + 1:
                prev = x
            else:
                sub_runs.append((s0, prev))
                s0 = prev = x
        sub_runs.append((s0, prev))

        for x0, x1 in sub_runs:
            # Tighten outer empty gx columns
            while x0 <= x1 and not any(
                int(info["grid_x"]) == x0 for gy in range(gy0, gy1 + 1) for _, info in tiles_by_gy.get(gy, ())
            ):
                x0 += 1
            while x1 >= x0 and not any(
                int(info["grid_x"]) == x1 for gy in range(gy0, gy1 + 1) for _, info in tiles_by_gy.get(gy, ())
            ):
                x1 -= 1
            if x0 > x1:
                continue
            rec = eval_rectangle(idx, x0, gy0, x1, gy1)
            if rec is not None and rec["resources"]["slices"] >= 100:
                results.append(rec)

    return results


def score_candidate(c: dict[str, Any]) -> tuple[int, int, int, int]:
    r = c["resources"]
    both_fit = 1 if all(v["fits_all"] for v in c["fit_check"].values()) else 0
    return (both_fit, r["dsp48e1"] > 0 and r["ramb36e1"] > 0, r["slices"] + r["ramb36e1"] * 40 + r["dsp48e1"] * 25, r["slices"])


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tilegrid", type=Path, default=Path("/prjxray-db/kintex7/xc7k480t/tilegrid.json"))
    ap.add_argument("--out", type=Path, default=Path("docs/large_pr_window_candidates.json"))
    args = ap.parse_args()

    tg = json.loads(args.tilegrid.read_text(encoding="utf-8"))
    idx = build_indices(tg)

    single_row_candidates: list[dict[str, Any]] = []
    for (hf, rw), (gy0, gy1) in sorted(idx["row_spans"].items()):
        cands = find_maximal_runs_for_y(idx, gy0, gy1)
        for c in cands:
            c["half"] = hf
            c["row"] = rw
            single_row_candidates.append(c)

    single_row_candidates.sort(key=score_candidate, reverse=True)

    # Adjacent 2-row super-windows (same-half preferred for single ALLOWED_HALF)
    two_row_same_half: list[dict[str, Any]] = []
    two_row_cross_half: list[dict[str, Any]] = []
    ordered_rows = sorted(idx["row_spans"].items(), key=lambda kv: kv[1][0])
    for i in range(len(ordered_rows) - 1):
        (hf0, rw0), (gy0_a, gy1_a) = ordered_rows[i]
        (hf1, rw1), (gy0_b, gy1_b) = ordered_rows[i + 1]
        gy0, gy1 = min(gy0_a, gy0_b), max(gy1_a, gy1_b)
        cands = find_maximal_runs_for_y(idx, gy0, gy1)
        for c in cands:
            c["rows_covered"] = [{"half": hf0, "row": rw0}, {"half": hf1, "row": rw1}]
            c["same_half"] = (hf0 == hf1)
            if hf0 == hf1:
                two_row_same_half.append(c)
            else:
                two_row_cross_half.append(c)

    two_row_same_half.sort(key=score_candidate, reverse=True)
    two_row_cross_half.sort(key=score_candidate, reverse=True)

    out_data = {
        "device": "xc7k480t",
        "tilegrid_path": str(args.tilegrid),
        "excluded_forbidden_prefixes": list(FORBIDDEN_PREFIXES),
        "excluded_static_slice_boxes": {k: list(v) for k, v in STATIC_SLICE_BOXES.items()},
        "kernel_fit_budgets": KERNEL_BUDGETS,
        "best_1row_window": single_row_candidates[0] if single_row_candidates else None,
        "top_1row_candidates": single_row_candidates[:8],
        "best_2row_same_half_super_window": two_row_same_half[0] if two_row_same_half else None,
        "best_2row_cross_half_super_window": two_row_cross_half[0] if two_row_cross_half else None,
    }

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(out_data, indent=2) + "\n", encoding="utf-8")

    print(f"Found {len(single_row_candidates)} 1-row candidate(s), {len(two_row_same_half)} same-half 2-row candidate(s).")
    if out_data["best_1row_window"]:
        b = out_data["best_1row_window"]
        print("BEST 1-ROW:", json.dumps({
            "half": b["half"], "row": b["row"], "gx_gy": b["window_gx_gy"],
            "crs": b["clock_regions"], "slice": b["slice_bounds"],
            "res": b["resources"], "bt0": b["frame_columns"]["bt0_segments"],
            "bt1": b["frame_columns"]["bt1_segments"],
            "total_frames": b["frame_columns"]["total_frames"],
            "est_kb": b["frame_columns"]["est_partial_bit_kb"],
            "fits": {k: v["fits_all"] for k, v in b["fit_check"].items()},
        }))
    if out_data["best_2row_same_half_super_window"]:
        b2 = out_data["best_2row_same_half_super_window"]
        print("BEST 2-ROW SAME-HALF:", json.dumps({
            "rows": b2["rows_covered"], "gx_gy": b2["window_gx_gy"],
            "crs": b2["clock_regions"], "slice": b2["slice_bounds"],
            "res": b2["resources"], "bt0": b2["frame_columns"]["bt0_segments"],
            "bt1": b2["frame_columns"]["bt1_segments"],
            "total_frames": b2["frame_columns"]["total_frames"],
            "est_kb": b2["frame_columns"]["est_partial_bit_kb"],
            "fits": {k: v["fits_all"] for k, v in b2["fit_check"].items()},
        }))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
