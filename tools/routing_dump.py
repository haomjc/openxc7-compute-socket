#!/usr/bin/env python3
"""Dump nextpnr-himbaechel routed JSON into --preplaced, --prerouted, and --holdbufs files.

Matches the exact line formats parsed by himbaechel/uarch/xilinx/xilinx.cc:
  - preplaced: <cell name>\t<site/bel>
  - prerouted: <net name>\t<wire>;<pip>;<strength>;...
  - holdbufs:  <buf cell>\t<input net>\t<output net>\t<sink cell>\t<sink port>
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import re
from typing import Any

HOLDBUF_RE = re.compile(r"\$holdbuf\d+$")


def _select_top_module(jdata: dict[str, Any], top_name: str | None) -> tuple[str, dict[str, Any]]:
    modules = jdata.get("modules", {})
    if not modules:
        raise ValueError("Routed JSON contains no 'modules'")
    if top_name is not None:
        if top_name not in modules:
            raise ValueError(f"Top module {top_name!r} not found (available: {sorted(modules.keys())})")
        return top_name, modules[top_name]
    if len(modules) == 1:
        name = next(iter(modules.keys()))
        return name, modules[name]
    # Prefer module with the largest number of placed cells (NEXTPNR_BEL), then total cells.
    best_name = max(
        modules.keys(),
        key=lambda k: (
            sum(
                1
                for cv in modules[k].get("cells", {}).values()
                if cv.get("attributes", {}).get("NEXTPNR_BEL")
            ),
            len(modules[k].get("cells", {})),
        ),
    )
    return best_name, modules[best_name]


def _matches_any_prefix(name: str, prefixes: tuple[str, ...]) -> bool:
    return any(name.startswith(p) for p in prefixes)


def _is_holdbuf_cell(cname: str, cdata: dict[str, Any]) -> bool:
    if not HOLDBUF_RE.search(cname):
        return False
    ctype = str(cdata.get("type", ""))
    attrs = cdata.get("attributes", {})
    conns = cdata.get("connections", {})
    has_ports = ("A1" in conns and "O6" in conns) or ("I0" in conns and "O" in conns)
    if not has_ports:
        return False
    if ctype in ("SLICE_LUTX", "LUT1") or str(attrs.get("X_ORIG_TYPE", "")) == "LUT1":
        return True
    return False


def _choose_net_name(
    candidates: list[str],
    *,
    prefer: str | None = None,
    avoid: str | None = None,
) -> str | None:
    if not candidates:
        return None
    if prefer and prefer in candidates:
        return prefer
    filtered = [c for c in candidates if c != avoid] if avoid else list(candidates)
    if not filtered:
        return candidates[0]
    # Prefer non-holdbuf-output alias when looking for an input net, else deterministic sort.
    return sorted(filtered)[0]


def dump_routing(
    jdata: dict[str, Any],
    *,
    top_name: str | None = None,
    exclude_prefixes: tuple[str, ...] = (),
    exclude_internal_nets: bool = True,
) -> tuple[list[str], list[str], list[str], dict[str, Any]]:
    """Extract (preplaced_lines, prerouted_lines, holdbuf_lines, stats) from routed JSON."""
    chosen_top, mod = _select_top_module(jdata, top_name)
    cells: dict[str, dict[str, Any]] = mod.get("cells", {})
    netnames: dict[str, dict[str, Any]] = mod.get("netnames", {})

    # Build bit -> netnames and bit -> (driver_cells, sink_ports) maps.
    bit_to_nets: dict[int, list[str]] = {}
    for nname, ndata in netnames.items():
        for b in ndata.get("bits", []):
            if isinstance(b, int):
                bit_to_nets.setdefault(b, []).append(nname)

    bit_sinks: dict[int, list[tuple[str, str]]] = {}
    bit_all_cells: dict[int, set[str]] = {}
    for cname, cdata in cells.items():
        pdirs = cdata.get("port_directions", {})
        for pname, bits in cdata.get("connections", {}).items():
            direction = pdirs.get(pname, "")
            for b in bits:
                if isinstance(b, int):
                    bit_all_cells.setdefault(b, set()).add(cname)
                    if direction == "input":
                        bit_sinks.setdefault(b, []).append((cname, pname))

    excluded_cells = {
        cname for cname in cells if _matches_any_prefix(cname, exclude_prefixes)
    }

    # 1. preplaced: "<cell name>\t<site/bel>"
    preplaced: list[str] = []
    excluded_placed = 0
    for cname in sorted(cells.keys()):
        bel = cells[cname].get("attributes", {}).get("NEXTPNR_BEL", "")
        if not bel:
            continue
        if cname in excluded_cells:
            excluded_placed += 1
            continue
        preplaced.append(f"{cname}\t{bel}")

    # 2. prerouted: "<net name>\t<wire>;<pip>;<strength>;..."
    prerouted: list[str] = []
    excluded_routed = 0
    for nname in sorted(netnames.keys()):
        routing = netnames[nname].get("attributes", {}).get("ROUTING", "")
        if not routing:
            continue
        if _matches_any_prefix(nname, exclude_prefixes):
            excluded_routed += 1
            continue
        if exclude_internal_nets and excluded_cells:
            nbits = [b for b in netnames[nname].get("bits", []) if isinstance(b, int)]
            attached: set[str] = set()
            for b in nbits:
                attached.update(bit_all_cells.get(b, ()))
            if attached and attached.issubset(excluded_cells):
                excluded_routed += 1
                continue
        parts = routing.split(";")
        if len(parts) % 3 != 0:
            raise ValueError(
                f"Malformed ROUTING attribute for net {nname!r}: {len(parts)} tokens (not a multiple of 3)"
            )
        prerouted.append(f"{nname}\t{routing}")

    # 3. holdbufs: "<buf cell>\t<input net>\t<output net>\t<sink cell>\t<sink port>"
    holdbufs: list[str] = []
    holdbuf_cell_count = 0
    for cname in sorted(cells.keys()):
        if cname in excluded_cells:
            continue
        cdata = cells[cname]
        if not _is_holdbuf_cell(cname, cdata):
            continue
        holdbuf_cell_count += 1
        conns = cdata.get("connections", {})
        in_bits = conns.get("A1") if "A1" in conns else conns.get("I0", [])
        out_bits = conns.get("O6") if "O6" in conns else conns.get("O", [])
        if len(in_bits) != 1 or len(out_bits) != 1:
            continue
        in_bit, out_bit = in_bits[0], out_bits[0]
        if not isinstance(in_bit, int) or not isinstance(out_bit, int):
            continue
        expected_out = f"{cname}$net"
        out_net = _choose_net_name(bit_to_nets.get(out_bit, []), prefer=expected_out)
        in_net = _choose_net_name(bit_to_nets.get(in_bit, []), avoid=out_net)
        if not in_net or not out_net:
            continue
        for sink_cell, sink_port in sorted(bit_sinks.get(out_bit, [])):
            if sink_cell == cname or sink_cell in excluded_cells:
                continue
            holdbufs.append(f"{cname}\t{in_net}\t{out_net}\t{sink_cell}\t{sink_port}")

    stats = {
        "top_module": chosen_top,
        "total_cells": len(cells),
        "total_netnames": len(netnames),
        "preplaced_count": len(preplaced),
        "prerouted_count": len(prerouted),
        "holdbuf_cells": holdbuf_cell_count,
        "holdbuf_records": len(holdbufs),
        "excluded_placed_cells": excluded_placed,
        "excluded_routed_nets": excluded_routed,
    }
    return preplaced, prerouted, holdbufs, stats


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Extract nextpnr-himbaechel preplaced/prerouted/holdbufs TSVs")
    ap.add_argument("routed_json", type=Path, help="Path to nextpnr-himbaechel --write routed.json")
    ap.add_argument("--top", default=None, help="Top module name in routed JSON")
    ap.add_argument("--preplaced-out", type=Path, required=True)
    ap.add_argument("--prerouted-out", type=Path, required=True)
    ap.add_argument("--holdbufs-out", type=Path, required=True)
    ap.add_argument(
        "--exclude-prefix",
        action="append",
        default=[],
        help="Cell/net name prefix to exclude (repeatable, e.g. u_compute_zone.)",
    )
    ap.add_argument(
        "--keep-internal-excluded-nets",
        action="store_true",
        help="Do not exclude nets whose attached cells all match --exclude-prefix",
    )
    args = ap.parse_args(argv)

    jdata = json.loads(args.routed_json.read_text(encoding="utf-8"))
    preplaced, prerouted, holdbufs, stats = dump_routing(
        jdata,
        top_name=args.top,
        exclude_prefixes=tuple(args.exclude_prefix),
        exclude_internal_nets=not args.keep_internal_excluded_nets,
    )
    for path, lines in (
        (args.preplaced_out, preplaced),
        (args.prerouted_out, prerouted),
        (args.holdbufs_out, holdbufs),
    ):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(("\n".join(lines) + "\n") if lines else "", encoding="utf-8", newline="\n")
    print(json.dumps(stats, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
