#!/usr/bin/env python3
"""One-command production DPR kernel compiler for OpenXC7 7-series Compute Socket.

Given a kernel manifest.json and a built static harness directory (containing
top_socket.json, harness_*.json, pr_interface_*.txt, top_socket_patched.fasm,
chipdb_win_*.bin, and window_map_*.json), executes:
  1. Standalone Yosys synthesis -> block_<tag>.json (+ BRAM DOA/DOB_REG=0 & DSP check)
  2. gen_partial_bit.py build-window-netlist -> window_<tag>.json + pr_reserve_<tag>.txt
  3. nextpnr-himbaechel-prwin (router2 + congestion-spread HeAP, auto-retry seeds)
  4. Post-PnR audit (0 errors, overused=0, Fmax >= target, 0 forbidden BRAM reg attrs,
     only allowed comp_clk BUFHCLK tracks)
  5. Fast sparse frame pipeline:
       merge-fasm --window-only -> fasm2frames --sparse -> gen-partial --window-frames
     emitting partial_<tag>.bin + partial_<tag>_meta.json with embedded CRC32C check.
"""
from __future__ import annotations

import argparse
import glob
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys
import time
from typing import Any

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

import gen_partial_bit as gpb  # noqa: E402


def _find_single(harness_dir: Path, pattern: str, label: str) -> Path:
    matches = sorted(Path(p) for p in glob.glob(str(harness_dir / pattern)))
    if len(matches) == 1:
        return matches[0]
    if not matches:
        raise FileNotFoundError(f"Could not find {label} matching {pattern} in {harness_dir}")
    raise ValueError(f"Multiple {label} candidates matching {pattern} in {harness_dir}: {[m.name for m in matches]}")


def _extract_comp_clk_track(window_report: dict[str, Any]) -> int:
    clk_pins = [r for r in window_report.get("pinned", []) if r.get("port") == "clk"]
    if len(clk_pins) != 1:
        raise ValueError(f"Expected 1 pinned 'clk' port in window report, found {clk_pins}")
    m = re.search(r"BUFHCLK(\d+)", str(clk_pins[0].get("bel", "")))
    if not m:
        raise ValueError(f"Could not parse BUFHCLK track from clk BEL {clk_pins[0]!r}")
    return int(m.group(1))


def _audit_block_json(block_json: Path) -> dict[str, int]:
    data = json.loads(block_json.read_text(encoding="utf-8"))
    top = data["modules"]["compute_kernel_top"]
    cells = top.get("cells", {})
    n_r36 = n_r18 = n_dsp = 0
    for cname, cdata in cells.items():
        ctype = cdata.get("type", "")
        params = cdata.get("parameters", {})
        if ctype in ("RAMB36E1", "RAMB18E1"):
            if ctype == "RAMB36E1":
                n_r36 += 1
            else:
                n_r18 += 1
            for rk in ("DOA_REG", "DOB_REG"):
                val = params.get(rk)
                if val is not None and int(str(val), 0 if str(val).startswith("0x") else 2 if set(str(val)) <= {"0", "1"} else 10) != 0:
                    raise ValueError(f"Forbidden {rk}={val} on BRAM cell {cname} in {block_json}")
        elif ctype == "DSP48E1":
            n_dsp += 1
    return {"cells": len(cells), "ramb36": n_r36, "ramb18": n_r18, "dsp48": n_dsp}


def _audit_window_fasm(
    fasm_path: Path,
    allowed_track: int,
    *,
    expect_brams: int | None = None,
    expect_dsps: int | None = None,
) -> dict[str, Any]:
    lines = fasm_path.read_text(encoding="utf-8").splitlines()
    fset = set(lines)
    in_use = [ln for ln in lines if re.match(r"^BRAM_[LR]_X\d+Y\d+\.RAMB18_Y[01]\.IN_USE$", ln)]
    for ln in in_use:
        pref = ln[: -len(".IN_USE")]
        for bad in (f"{pref}.DOA_REG", f"{pref}.DOB_REG", f"{pref}.ZINV_REGCLKB"):
            if bad in fset:
                raise ValueError(f"Forbidden BRAM pipeline feature {bad} in {fasm_path}")
    dsp_hits = sorted(
        set(
            re.findall(
                r"DSP_[LR]_X\d+Y\d+\.DSP_[01]\.IN_USE|DSP_[LR]_X\d+Y\d+\.DSP48\.DSP_[01]",
                "\n".join(lines),
            )
        )
    )
    bad_tracks = []
    seen_tracks: set[int] = set()
    for ln in lines:
        if ln.startswith("HCLK_"):
            for m in re.finditer(r"BUFHCLK(\d+)", ln):
                t = int(m.group(1))
                seen_tracks.add(t)
                if t != allowed_track:
                    bad_tracks.append(ln)
    if bad_tracks:
        raise ValueError(f"Window FASM uses disallowed BUFHCLK track(s) (expected {allowed_track}): {bad_tracks[:5]}")
    if expect_brams is not None and len(in_use) != expect_brams:
        raise ValueError(f"BRAM RAMB18 half mismatch: got {len(in_use)} expected {expect_brams}")
    if expect_dsps is not None and len(dsp_hits) != expect_dsps:
        raise ValueError(f"DSP48 site mismatch: got {len(dsp_hits)} expected {expect_dsps} ({dsp_hits})")
    return {
        "bram_r18_halves": len(in_use),
        "dsp48_sites": len(dsp_hits),
        "hclk_tracks": sorted(seen_tracks),
    }


def _check_pnr_log(log_path: Path, target_mhz: float) -> tuple[bool, float, int]:
    txt = log_path.read_text(encoding="utf-8", errors="replace")
    ov_list = re.findall(r"overused\s*=\s*(\d+)", txt)
    ov = int(ov_list[-1]) if ov_list else -1
    f_list = re.findall(r"Max frequency for clock\s+'clk':\s*([\d.]+)\s*MHz", txt)
    fmax = float(f_list[-1]) if f_list else 0.0
    ok = ("0 errors" in txt) and (ov == 0) and (fmax >= target_mhz)
    return ok, fmax, ov


def _run_docker(name: str, mounts: list[tuple[Path, str, str]], image: str, cmd: list[str]) -> None:
    subprocess.run(["docker", "rm", "-f", name], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
    docker_cmd = ["docker", "run", "--rm", "--name", name]
    for host_p, cont_p, mode in mounts:
        docker_cmd.extend(["-v", f"{host_p.resolve()}:{cont_p}:{mode}"])
    docker_cmd.append(image)
    docker_cmd.extend(cmd)
    subprocess.run(docker_cmd, check=True)


def run_build(args: argparse.Namespace) -> dict[str, Any]:
    t_total0 = time.monotonic()
    manifest_path = args.manifest.resolve()
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    tag = args.tag or str(manifest["name"])
    repo_root = manifest_path.parent.parent.parent
    contract_dir = repo_root / "contract"
    if not contract_dir.is_dir():
        raise FileNotFoundError(f"Expected contract/ directory at {contract_dir}")

    harness_dir = args.harness_dir.resolve()
    out_dir = args.out_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    harness_json = harness_dir / "top_socket.json"
    harness_fasm = harness_dir / "top_socket_patched.fasm"
    for req in (harness_json, harness_fasm):
        if not req.is_file():
            raise FileNotFoundError(f"Missing required harness file: {req}")
    pr_interface = _find_single(harness_dir, "pr_interface_*.txt", "pr_interface")
    chipdb_win = _find_single(harness_dir, "chipdb_win*.bin", "chipdb_win")
    window_map = _find_single(harness_dir, "window_map*.json", "window_map")

    window_str = args.window
    if not window_str:
        if "pr_window" not in manifest:
            raise ValueError("Pass --window x0,y0,x1,y1 (manifest has no pr_window)")
        window_str = ",".join(str(int(v)) for v in manifest["pr_window"])
    window = gpb.parse_window(window_str)

    allow_bt1 = bool(args.allow_bt1)
    allow_dsp = bool(args.allow_dsp)
    target_mhz = float(args.target_mhz if args.target_mhz is not None else manifest.get("target_clk_mhz", 100.0))
    idcode = int(str(args.idcode), 0)
    prwin_bin = Path(args.prwin_bin).resolve()
    if not prwin_bin.is_file():
        raise FileNotFoundError(f"nextpnr-himbaechel-prwin binary not found: {prwin_bin}")

    block_json = out_dir / f"block_{tag}.json"
    win_json = out_dir / f"window_{tag}.json"
    win_reserve = out_dir / f"pr_reserve_{tag}.txt"
    win_report = out_dir / f"window_{tag}_report.json"
    win_fasm = out_dir / f"window_{tag}.fasm"
    win_log = out_dir / f"win_{tag}.log"
    wo_fasm = out_dir / f"window_only_{tag}.fasm"
    wo_frames = out_dir / f"window_only_{tag}.frames"
    partial_bin = out_dir / f"partial_{tag}.bin"
    partial_meta = out_dir / f"partial_{tag}_meta.json"

    # Stage 1: Standalone Yosys synthesis
    t_s1 = time.monotonic()
    if not args.skip_synth:
        rtl_paths = []
        kdir = manifest_path.parent
        for rel in manifest["rtl_files"]:
            rp = (kdir / rel).resolve()
            if not rp.is_file():
                raise FileNotFoundError(f"Manifest RTL file missing: {rp}")
            rtl_paths.append(rp)
        # Map host repo_root -> /repo inside Docker
        cont_rtl = []
        for rp in rtl_paths:
            rel_repo = rp.relative_to(repo_root)
            cont_rtl.append(f"/repo/{rel_repo.as_posix()}")
        frontend = str(manifest.get("frontend", "verilog")).lower()
        read_cmd = (
            f"read_slang --top compute_kernel_top -I /repo/contract {' '.join(cont_rtl)}"
            if frontend == "slang"
            else f"read_verilog -sv -I/repo/contract {' '.join(cont_rtl)}"
        )
        clk_khz = int(round(target_mhz * 1000.0))
        ys_script = (
            f"{read_cmd}; "
            "synth_xilinx -flatten -abc9 -noiopad -noclkbuf -arch xc7 -nosrl -top compute_kernel_top; "
            "clean; check -noinit; "
            f"write_json /out/{block_json.name}"
        )
        _run_docker(
            f"dpr_synth_{tag}",
            [(repo_root, "/repo", "ro"), (out_dir, "/out", "rw")],
            args.synth_image,
            ["bash", "-lc", f"set -euo pipefail; yosys -D SOCK_TARGET_CLK_KHZ={clk_khz} -p \"{ys_script}\" > /out/synth_{tag}.log 2>&1"
             if frontend != "slang"
             else f"set -euo pipefail; yosys -p \"{ys_script}\" > /out/synth_{tag}.log 2>&1"],
        )
    block_stats = _audit_block_json(block_json)
    synth_s = time.monotonic() - t_s1
    print(f"[1/5] block_{tag}.json OK ({synth_s:.2f}s): {block_stats}")

    # Stage 2: build-window-netlist
    t_s2 = time.monotonic()
    bdata = json.loads(block_json.read_text(encoding="utf-8"))
    hdata = json.loads(harness_json.read_text(encoding="utf-8"))
    iflines = pr_interface.read_text(encoding="utf-8").splitlines()
    wmap = json.loads(window_map.read_text(encoding="utf-8"))
    out_nl, reserved, rep = gpb.build_window_netlist(bdata, hdata, iflines, wmap)
    win_json.write_text(json.dumps(out_nl, separators=(",", ":")) + "\n", encoding="utf-8", newline="\n")
    win_reserve.write_text(("\n".join(reserved) + "\n") if reserved else "", encoding="utf-8", newline="\n")
    win_report.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8", newline="\n")
    comp_track = args.comp_clk_track if args.comp_clk_track is not None else _extract_comp_clk_track(rep)
    bwn_s = time.monotonic() - t_s2
    print(
        f"[2/5] build-window-netlist OK ({bwn_s:.2f}s): pinned={rep['used_port_bits_pinned']} "
        f"const_out={rep['const_output_bits_pinned']} extra_out={rep['extra_output_crossings_pinned']} "
        f"reexit_out={rep['output_reexit_pinned']} reserved={rep['reserved_bels_count']} comp_clk_track={comp_track}"
    )

    # Stage 3: nextpnr-himbaechel-prwin (with seed auto-retry)
    t_s3 = time.monotonic()
    seeds = [int(args.seed)]
    for s in (2, 3, 4):
        if s not in seeds and args.max_retries > len(seeds) - 1:
            seeds.append(s)
    used_seed = None
    fmax_mhz = 0.0
    for s in seeds:
        cs_flag = "--placer-heap-congestion-spread" if args.congestion_spread else ""
        cmd_str = (
            f"set -euo pipefail; "
            f"nextpnr-himbaechel-prwin "
            f"--device xc7k480tffg1156-2 "
            f"--chipdb /harness/{chipdb_win.name} "
            f"--json /out/{win_json.name} "
            f"--router router2 "
            f"--placer-heap-beta {args.beta} {cs_flag} "
            f"--freq {target_mhz} --timing-allow-fail --seed {s} "
            f"-o pr-reserve=/out/{win_reserve.name} "
            f"-o fasm=/out/{win_fasm.name} "
            f"> /out/{win_log.name} 2>&1"
        )
        try:
            _run_docker(
                f"dpr_pnr_{tag}_s{s}",
                [
                    (harness_dir, "/harness", "ro"),
                    (out_dir, "/out", "rw"),
                    (prwin_bin, "/usr/local/bin/nextpnr-himbaechel-prwin", "ro"),
                ],
                args.synth_image,
                ["bash", "-lc", cmd_str],
            )
            ok, fmax_mhz, ov = _check_pnr_log(win_log, target_mhz)
            if ok:
                used_seed = s
                break
            print(f"  [retry] seed={s} did not meet gate (fmax={fmax_mhz:.2f} MHz, overused={ov})")
        except subprocess.CalledProcessError:
            print(f"  [retry] seed={s} exited non-zero; see {win_log}")
    if used_seed is None:
        raise RuntimeError(f"nextpnr-himbaechel-prwin failed to converge for {tag} across seeds {seeds}")
    pnr_s = time.monotonic() - t_s3
    print(f"[3/5] nextpnr-himbaechel-prwin OK ({pnr_s:.2f}s): seed={used_seed} clk={fmax_mhz:.2f} MHz overused=0")

    # Stage 4: Window FASM audit
    fasm_audit = _audit_window_fasm(
        win_fasm,
        comp_track,
        expect_brams=args.expect_brams,
        expect_dsps=args.expect_dsps,
    )
    print(f"[4/5] Window FASM audit OK: {fasm_audit}")

    # Stage 5: Fast sparse frame pipeline
    t_s5 = time.monotonic()
    _run_docker(
        f"dpr_fastframes_{tag}",
        [
            (THIS_DIR, "/tools", "ro"),
            (harness_dir, "/harness", "ro"),
            (out_dir, "/out", "rw"),
        ],
        args.synth_image,
        [
            "bash",
            "-lc",
            (
                "set -euo pipefail; "
                f"python3 /tools/gen_partial_bit.py merge-fasm "
                f"--window {window_str} "
                f"--tilegrid /prjxray-db/kintex7/xc7k480t/tilegrid.json "
                f"--harness /harness/{harness_fasm.name} "
                f"--window-fasm /out/{win_fasm.name} "
                f"--comp-clk-tracks {comp_track} "
                f"{'--allow-bt1' if allow_bt1 else ''} "
                f"{'--allow-dsp' if allow_dsp else ''} "
                f"--window-only "
                f"--out /out/{wo_fasm.name}; "
                f"fasm2frames --part xc7k480tffg1156-2 --db-root /prjxray-db/kintex7 --sparse "
                f"/out/{wo_fasm.name} /out/{wo_frames.name}; "
                f"python3 /tools/gen_partial_bit.py gen-partial "
                f"--window {window_str} "
                f"--tilegrid /prjxray-db/kintex7/xc7k480t/tilegrid.json "
                f"--window-frames /out/{wo_frames.name} "
                f"--idcode 0x{idcode:08X} "
                f"{'--allow-bt1' if allow_bt1 else ''} "
                f"{'--allow-dsp' if allow_dsp else ''} "
                f"--out /out/{partial_bin.name} "
                f"--meta /out/{partial_meta.name}"
            ),
        ],
    )
    meta = json.loads(partial_meta.read_text(encoding="utf-8"))
    raw = partial_bin.read_bytes()
    _end_crc, checks = gpb.walk_xilinx_bitstream_crc(raw)
    if not checks or any(got != exp for _i, got, exp in checks):
        raise ValueError(f"CRC32C check failed on {partial_bin}: {checks}")
    sha256 = hashlib.sha256(raw).hexdigest()
    frames_s = time.monotonic() - t_s5
    total_s = time.monotonic() - t_total0
    summary = {
        "tag": tag,
        "window": list(window),
        "block_stats": block_stats,
        "comp_clk_track": comp_track,
        "seed": used_seed,
        "fmax_mhz": fmax_mhz,
        "fasm_audit": fasm_audit,
        "partial_bin": str(partial_bin),
        "partial_bytes": len(raw),
        "partial_sha256": sha256,
        "crc32c": f"0x{checks[0][1]:08X}",
        "total_frames": meta["total_frames"],
        "outside_diff_frames": meta["outside_diff_frames"],
        "flush_words_total": meta["flush_words_total"],
        "timing_s": {
            "synth": round(synth_s, 2),
            "build_window_netlist": round(bwn_s, 2),
            "pnr": round(pnr_s, 2),
            "fast_frames": round(frames_s, 2),
            "total": round(total_s, 2),
        },
    }
    print(f"[5/5] PARTIAL OK ({frames_s:.2f}s, total {total_s:.2f}s): {json.dumps(summary, indent=2)}")
    return summary


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="One-command DPR kernel compiler (Yosys -> prwin -> fast sparse partial)")
    ap.add_argument("--manifest", type=Path, required=True, help="Path to kernel manifest.json")
    ap.add_argument("--harness-dir", type=Path, required=True, help="Built static harness directory")
    ap.add_argument("--out-dir", type=Path, required=True, help="Output directory for window & partial artifacts")
    ap.add_argument("--window", default=None, help="x0,y0,x1,y1 in chipdb tile coords (defaults to manifest pr_window)")
    ap.add_argument("--comp-clk-track", type=int, default=None, help="Override auto-detected comp_clk BUFHCLK track")
    ap.add_argument("--allow-bt1", action="store_true")
    ap.add_argument("--allow-dsp", action="store_true")
    ap.add_argument("--target-mhz", type=float, default=None)
    ap.add_argument("--idcode", default=f"0x{gpb.DEFAULT_IDCODE:08X}")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--max-retries", type=int, default=3, help="Auto-retry seeds 2..4 on congestion/Fmax miss")
    ap.add_argument("--beta", type=float, default=0.35, help="HeAP max density (0.35 avoids west-border crowding)")
    ap.add_argument("--no-congestion-spread", dest="congestion_spread", action="store_false")
    ap.set_defaults(congestion_spread=True)
    ap.add_argument("--synth-image", default="openxc7-20261230:latest")
    ap.add_argument("--prwin-bin", required=True, help="Path to nextpnr-himbaechel-prwin binary")
    ap.add_argument("--skip-synth", action="store_true", help="Reuse existing block_<tag>.json")
    ap.add_argument("--tag", default=None, help="Artifact suffix (defaults to manifest name)")
    ap.add_argument("--expect-brams", type=int, default=None, help="Optional asserted RAMB18 half count")
    ap.add_argument("--expect-dsps", type=int, default=None, help="Optional asserted DSP48E1 site count")
    return ap


def main(argv: list[str] | None = None) -> int:
    ap = build_parser()
    args = ap.parse_args(argv)
    run_build(args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
