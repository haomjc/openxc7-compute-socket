#!/usr/bin/env python3
"""Manifest-driven Compute Socket v1 SoC composer (Layer A tooling)."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

REQUIRED_FIELDS = (
    "name",
    "version",
    "license",
    "vendor_id",
    "kernel_id",
    "enable_ch0",
    "enable_ch1",
    "enable_axis",
    "target_clk_mhz",
    "rtl_files",
)


def replace_exact(text: str, old: str, new: str, label: str) -> str:
    if text.count(old) != 1:
        raise ValueError(f'Template mismatch for {label}: count={text.count(old)}')
    return text.replace(old, new, 1)


def _generate_pre_place(template_path: Path, out_path: Path, manifest: dict) -> None:
    src = template_path.read_text(encoding="utf-8")

    # 1. Update top module name & JSON path (overridable via SOCKET_TOP_JSON env var)
    old_open = 'with open("/work/build/top_x8_dual_dma.json", "r", encoding="utf-8") as f:'
    new_open = (
        'import os\n'
        'with open(os.environ.get("SOCKET_TOP_JSON", "/work/build/top_x8_dual_dma.json"), "r", encoding="utf-8") as f:'
    )
    if old_open not in src:
        raise ValueError(f"Template missing expected JSON open line: {old_open}")
    src = src.replace(old_open, new_open, 1)

    old_mod = 'jmod = jdata["modules"]["ypcb_pcie_x8_dual_ddr3_800_dma_top"]'
    new_mod = 'jmod = jdata["modules"]["ypcb_pcie_x8_dual_ddr3_socket_top"]'
    if old_mod not in src:
        raise ValueError(f"Template missing expected top module lookup: {old_mod}")
    src = src.replace(old_mod, new_mod, 1)

    dpr_mode = bool(manifest.get("dpr_mode", False))
    pr_window = None
    if dpr_mode:
        raw_win = manifest.get("pr_window")
        if not isinstance(raw_win, list) or len(raw_win) != 4:
            raise ValueError(f"dpr_mode requires manifest pr_window=[x0,y0,x1,y1], got {raw_win!r}")
        pr_window = tuple(int(v) for v in raw_win)
        if pr_window[0] < 0 or pr_window[1] < 0 or pr_window[0] > pr_window[2] or pr_window[1] > pr_window[3]:
            raise ValueError(f"Invalid pr_window bounds: {pr_window}")
    clk_khz = int(round(float(manifest["target_clk_mhz"]) * 1000.0))
    if clk_khz != 200000:
        src = replace_exact(
            src,
            '    "u_pcie_x8.in_module_mmcm.pipe_clock_i.userclk2_bufg.usrclk2_i1": "BUFGCTRL_X0Y13",\n}',
            '    "u_pcie_x8.in_module_mmcm.pipe_clock_i.userclk2_bufg.usrclk2_i1": "BUFGCTRL_X0Y13",\n'
            '    "g_comp_mmcm.u_bufg_comp_clk": "BUFGCTRL_X0Y2",\n}',
            "BUFG_PIN_MAP comp_clk",
        )
        src = replace_exact(
            src,
            '    elif bt == "MMCME2_ADV_MMCME2_ADV" and bs.startswith("MMCME2_ADV_X0Y3/"):\n        mmcm_bel = bs',
            '    elif bt == "MMCME2_ADV_MMCME2_ADV" and bs.startswith("MMCME2_ADV_X0Y3/"):\n        mmcm_bel = bs\n'
            '    elif bt == "MMCME2_ADV_MMCME2_ADV" and bs.startswith("MMCME2_ADV_X0Y1/"):\n        comp_mmcm_bel = bs',
            "comp_mmcm_bel scan",
        )
        src = replace_exact(
            src,
            "mmcm_bel = None\n",
            "mmcm_bel = None\ncomp_mmcm_bel = None\n",
            "comp_mmcm_bel init",
        )
        src = replace_exact(
            src,
            '    mmcm_bel = "MMCME2_ADV_X0Y3"\n    assert mmcm_bel in tg_all_sites, f"Missing {mmcm_bel} in tilegrid"',
            '    mmcm_bel = "MMCME2_ADV_X0Y3"\n    comp_mmcm_bel = "MMCME2_ADV_X0Y1"\n    assert mmcm_bel in tg_all_sites and comp_mmcm_bel in tg_all_sites, f"Missing MMCM sites"',
            "comp_mmcm_bel assert",
        )
        src = replace_exact(
            src,
            '    assert mmcm_bel, "Failed to find MMCME2_ADV_X0Y3 BEL"',
            '    assert mmcm_bel and comp_mmcm_bel, f"Failed to find MMCME2_ADV BELs: {mmcm_bel}, {comp_mmcm_bel}"',
            "comp_mmcm_bel assert legacy",
        )
        src = replace_exact(
            src,
            '    elif "MMCME2_ADV" in ct_str:\n        cell.setAttr("LOC" if IS_HIMBAECHEL else "BEL", mmcm_bel)\n        pinned_mmcm += 1\n        print(f"PRE_PLACE_CONSTRAINED_MMCM: {cn} -> {mmcm_bel}", flush=True)',
            '    elif "MMCME2_ADV" in ct_str:\n'
            '        t_mmcm = comp_mmcm_bel if "g_comp_mmcm" in cn else mmcm_bel\n'
            '        cell.setAttr("LOC" if IS_HIMBAECHEL else "BEL", t_mmcm)\n'
            '        pinned_mmcm += 1\n'
            '        print(f"PRE_PLACE_CONSTRAINED_MMCM: {cn} -> {t_mmcm}", flush=True)',
            "comp_mmcm_bel pin",
        )
        src = replace_exact(
            src,
            'assert pinned_mmcm == 1, f"Expected 1 MMCME2_ADV cell, got {pinned_mmcm}"',
            'assert pinned_mmcm == 2, f"Expected 2 MMCME2_ADV cells, got {pinned_mmcm}"',
            "pinned_mmcm==2",
        )

    src = replace_exact(
        src,
        'd0_hits = [cv for cn, cv in jcells.items() if "u_bufg_clk200_0" in cn and "O" in cv.get("connections", {})]\n'
        'assert len(d0_hits) == 1, f"Expected 1 u_bufg_clk200_0, got {len(d0_hits)}"\n'
        'd0_bit = d0_hits[0]["connections"]["O"][0]\n'
        'assert isinstance(d0_bit, int)',
        'd0_hits = [cv for cn, cv in jcells.items() if "u_bufg_clk200_0" in cn and "O" in cv.get("connections", {})]\n'
        'assert len(d0_hits) == 1, f"Expected 1 u_bufg_clk200_0, got {len(d0_hits)}"\n'
        'd0_bit = d0_hits[0]["connections"]["O"][0]\n'
        'assert isinstance(d0_bit, int)\n'
        'comp_hits = [cv for cn, cv in jcells.items() if "u_bufg_comp_clk" in cn and "O" in cv.get("connections", {})]\n'
        'comp_bit = comp_hits[0]["connections"]["O"][0] if comp_hits else d0_bit\n'
        'assert isinstance(comp_bit, int)',
        "comp_bit lookup",
    )

    # 2. Recognize compute kernel + clock-domain-split Compute Socket CDC bridges
    old_owner = '    elif (\n        "u_compute_zone" in cn\n        or "compute_zone_anchor" in src\n        or (ct in FF_JSON_TYPES and (cbit == d0_bit or cbit == d1_bit))\n    ):'
    if dpr_mode:
        dec_owner_snippet = (
            '    elif "u_pr_decoupler" in cn:\n'
            '        if ct in FF_JSON_TYPES or ct in COMB_JSON_TYPES:\n'
            '            json_owner[cn] = "c0_sock_sys"\n'
            '    elif "u_sock_csr_cdc" in cn:\n'
            '        if ct in FF_JSON_TYPES or ct in COMB_JSON_TYPES:\n'
            '            json_owner[cn] = "csr"\n'
            if (manifest["enable_ch0"] and not manifest["enable_ch1"])
            else (
                '    elif "u_pr_decoupler" in cn and ("m0" in cn or "ch0" in cn):\n'
                '        if ct in FF_JSON_TYPES or ct in COMB_JSON_TYPES:\n'
                '            json_owner[cn] = "c0_sock_sys"\n'
                '    elif "u_pr_decoupler" in cn and ("m1" in cn or "ch1" in cn):\n'
                '        if ct in FF_JSON_TYPES or ct in COMB_JSON_TYPES:\n'
                '            json_owner[cn] = "c1_sock_sys"\n'
                '    elif "u_pr_decoupler" in cn and "axis" in cn:\n'
                '        if ct in FF_JSON_TYPES or ct in COMB_JSON_TYPES:\n'
                '            json_owner[cn] = "dma_125m"\n'
                '    elif "u_sock_csr_cdc" in cn or "u_pr_decoupler" in cn:\n'
                '        if ct in FF_JSON_TYPES or ct in COMB_JSON_TYPES:\n'
                '            json_owner[cn] = "csr"\n'
            )
        )
        new_owner = (
            '    elif "u_sock_axis_cdc" in cn:\n'
            '        if ct in FF_JSON_TYPES or ct in COMB_JSON_TYPES:\n'
            '            json_owner[cn] = "dma_125m"\n'
            '    elif "u_sock_c0_cdc" in cn:\n'
            '        if ct in FF_JSON_TYPES or ct in COMB_JSON_TYPES:\n'
            '            json_owner[cn] = "c0_sock_sys"\n'
            '    elif "u_sock_c1_cdc" in cn:\n'
            '        if ct in FF_JSON_TYPES or ct in COMB_JSON_TYPES:\n'
            '            json_owner[cn] = "c1_sock_sys"\n'
            + dec_owner_snippet
            + '    elif "jtag_bscan_axil_bridge" in src or "u_jtag" in cn:\n'
            '        if ct in FF_JSON_TYPES and cbit == ctrl_bit:\n'
            '            json_owner[cn] = "csr"\n'
            '    elif "u_compute_zone" in cn:'
        )
    else:
        new_owner = (
            '    elif "u_sock_axis_cdc" in cn:\n'
            '        if ct in FF_JSON_TYPES:\n'
            '            if cbit == dma125_bit:\n'
            '                json_owner[cn] = "dma_125m"\n'
            '            elif cbit == comp_bit:\n'
            '                json_owner[cn] = "compute"\n'
            '        # Do not seed u_sock_axis_cdc BRAMs; they are placed in compute_bram_region\n'
            '    elif "u_sock_c0_cdc" in cn:\n'
            '        if ct in FF_JSON_TYPES:\n'
            '            if cbit == ctrl_bit:\n'
            '                json_owner[cn] = "c0_sock_sys"\n'
            '            elif cbit == comp_bit:\n'
            '                json_owner[cn] = "compute"\n'
            '    elif "u_sock_c1_cdc" in cn:\n'
            '        if ct in FF_JSON_TYPES:\n'
            '            if cbit == ctrl_bit:\n'
            '                json_owner[cn] = "c1_sock_sys"\n'
            '            elif cbit == comp_bit:\n'
            '                json_owner[cn] = "compute"\n'
            '    elif "u_sock_csr_cdc" in cn:\n'
            '        if ct in FF_JSON_TYPES:\n'
            '            if cbit == ctrl_bit:\n'
            '                json_owner[cn] = "csr"\n'
            '            elif cbit == comp_bit:\n'
            '                json_owner[cn] = "compute"\n'
            '    elif "jtag_bscan_axil_bridge" in src or "u_jtag" in cn:\n'
            '        if ct in FF_JSON_TYPES and cbit == ctrl_bit:\n'
            '            json_owner[cn] = "csr"\n'
            '    elif (\n'
            '        "u_compute_zone" in cn\n'
            '        or "compute_kernel_top" in src\n'
            '        or (ct in FF_JSON_TYPES and (cbit == comp_bit or cbit == d0_bit or cbit == d1_bit))\n'
            '    ):'
        )
    if old_owner not in src:
        raise ValueError("Template missing expected u_compute_zone ownership block")
    src = src.replace(old_owner, new_owner, 1)

    # Fix double json_owner assignment indentation when replacing elif chain
    src = src.replace(
        '            elif cbit == comp_bit:\n'
        '                json_owner[cn] = "compute"\n'
        '    elif (\n'
        '        "u_compute_zone" in cn\n'
        '        or "compute_kernel_top" in src\n'
        '        or (ct in FF_JSON_TYPES and (cbit == comp_bit or cbit == d0_bit or cbit == d1_bit))\n'
        '    ):\n'
        '        json_owner[cn] = "compute"',
        '            elif cbit == comp_bit:\n'
        '                json_owner[cn] = "compute"\n'
        '    elif (\n'
        '        "u_compute_zone" in cn\n'
        '        or "compute_kernel_top" in src\n'
        '        or (ct in FF_JSON_TYPES and (cbit == comp_bit or cbit == d0_bit or cbit == d1_bit))\n'
        '    ):\n'
        '        json_owner[cn] = "compute"',
        1,
    )
    # Remove duplicate json_owner assignment on the outer elif branch for CDC bridges
    bad_cdc_tail = (
        '    elif "u_sock_axis_cdc" in cn:\n'
        '        if ct in FF_JSON_TYPES:\n'
        '            if cbit == dma125_bit:\n'
        '                json_owner[cn] = "dma_125m"\n'
        '            elif cbit == comp_bit:\n'
        '                json_owner[cn] = "compute"\n'
        '        # Do not seed u_sock_axis_cdc BRAMs; they are placed in compute_bram_region\n'
    )
    if not dpr_mode:
        assert bad_cdc_tail in src

    # 3. Also route non-MIM compute BRAMs and DSP48E1 slices into dedicated compute regions
    old_bram_filter = '    elif "RAMB36" in ct_str or "RAMBFIFO36" in ct_str or "RAMB18" in ct_str:\n        dma_bram_cells.append(cname_obj)'
    if dpr_mode:
        new_bram_filter = (
            '    elif "u_compute_zone" in cn:\n'
            '        if "RAMB36" in ct_str or "RAMBFIFO36" in ct_str or "RAMB18" in ct_str:\n'
            '            compute_bram_cells.append(cname_obj)\n'
            '        elif "DSP48E1" in ct_str:\n'
            '            compute_dsp_cells.append(cname_obj)\n'
            '    elif "u_sock_c0_cdc" in cn or "u_sock_c1_cdc" in cn:\n'
            '        if "RAMB36" in ct_str or "RAMBFIFO36" in ct_str or "RAMB18" in ct_str:\n'
            '            compute_bram_cells.append(cname_obj)\n'
            '    elif "RAMB36" in ct_str or "RAMBFIFO36" in ct_str or "RAMB18" in ct_str:\n'
            '        dma_bram_cells.append(cname_obj)'
        )
    else:
        new_bram_filter = (
            '    elif "u_sock_c0_cdc" in cn or "u_sock_c1_cdc" in cn or "u_sock_axis_cdc" in cn or "u_compute_zone" in cn:\n'
            '        if "RAMB36" in ct_str or "RAMBFIFO36" in ct_str or "RAMB18" in ct_str:\n'
            '            compute_bram_cells.append(cname_obj)\n'
            '        elif "DSP48E1" in ct_str:\n'
            '            compute_dsp_cells.append(cname_obj)\n'
            '    elif "RAMB36" in ct_str or "RAMBFIFO36" in ct_str or "RAMB18" in ct_str:\n'
            '        dma_bram_cells.append(cname_obj)'
        )
    if old_bram_filter not in src:
        raise ValueError("Template missing expected dma_bram_cells collection block")
    src = src.replace("dma_bram_cells = []\n", "dma_bram_cells = []\ncompute_bram_cells = []\ncompute_dsp_cells = []\n", 1)
    src = src.replace(old_bram_filter, new_bram_filter, 1)

    if dpr_mode:
        src = replace_exact(
            src,
            '    if "u_ddr3_ch0_wrap" in cn or "u_ddr3_ch1_wrap" in cn:\n        continue',
            '    if "u_ddr3_ch0_wrap" in cn or "u_ddr3_ch1_wrap" in cn:\n        continue\n'
            '    if any(p in cn for p in ("u_sock_csr_cdc", "u_sock_c0_cdc", "u_sock_c1_cdc", "u_sock_axis_cdc", "u_pr_decoupler")):\n'
            '        continue',
            "dpr FFD_ALIGNED static guard",
        )
        src = replace_exact(
            src,
            '        if json_owner.get(cn) != r_d:' + '\n' + '            json_owner[cn] = r_d',
            '        if r_d != "compute" and json_owner.get(cn) != r_d:' + '\n' + '            json_owner[cn] = r_d',
            "dpr FFD_ALIGNED compute guard",
        )
        if not manifest.get("floorplan"):
            src = replace_exact(
                src,
                'apply_region("compute_region",   "compute",   33,  161, 48,     189, 3.0)',
                'print(f"PRE_PLACE_DPR_MODE: compute_region delegated to -o pr-window={PR_WINDOW} -o pr-cells={PR_CELLS_PREFIX}", flush=True)',
                "dpr skip slice compute_region",
            )

    # 4. Expand compute_region cleanly for larger kernels when memory channels are enabled
    old_comp_assert = 'assert reg_ffs["compute"] >= 95, f"compute FF count too low: {reg_ffs[\'compute\']}"'
    new_comp_assert = 'assert reg_ffs["compute"] >= 1, f"compute FF count too low: {reg_ffs[\'compute\']}"'
    if old_comp_assert not in src:
        raise ValueError("Template missing expected compute FF assertion")
    src = src.replace(old_comp_assert, new_comp_assert, 1)

    fp_cfg = manifest.get("floorplan")
    bram_cfg = manifest.get("bram_region")
    bram_bx = tuple(int(v) for v in bram_cfg["bx"]) if bram_cfg else (4, 5, 6)
    bram_sy0 = int(bram_cfg["sy0"]) if bram_cfg else 140
    bram_sy1 = int(bram_cfg["sy1"]) if bram_cfg else 250

    dsp_cfg = manifest.get("dsp_region")
    dsp_dx0 = int(dsp_cfg["dx0"]) if dsp_cfg else 2
    dsp_dy0 = int(dsp_cfg["dy0"]) if dsp_cfg else 52
    dsp_dx1 = int(dsp_cfg["dx1"]) if dsp_cfg else 5
    dsp_dy1 = int(dsp_cfg["dy1"]) if dsp_cfg else 79

    dsp_pin_cfg = manifest.get("dsp_pin_grid")
    if dsp_pin_cfg:
        _pin_cols = int(dsp_pin_cfg["cols"])
        _pin_chain = int(dsp_pin_cfg["chain_len"])
        _pin_dx_list = [int(v) for v in dsp_pin_cfg["dx_list"]]
        _pin_dy_bases = [int(v) for v in dsp_pin_cfg["dy_bases"]]
        _pin_col_re = str(dsp_pin_cfg.get("col_re", r"g_col\[(\d+)\]\.g_pe\[(\d+)\]"))
        if _pin_cols <= 0 or _pin_chain <= 0 or not _pin_dx_list or not _pin_dy_bases:
            raise ValueError(f"Invalid dsp_pin_grid configuration: {dsp_pin_cfg}")
        if len(_pin_dx_list) * len(_pin_dy_bases) < _pin_cols:
            raise ValueError(
                f"dsp_pin_grid capacity {len(_pin_dx_list) * len(_pin_dy_bases)} < cols {_pin_cols}"
            )
        dsp_section = f"""
if compute_dsp_cells:
    _dsp_xy_set = {{(dx, dy) for dx, dy, _ in dsp_bels}}
    _dsp_xy_to_bel = {{(dx, dy): bel for dx, dy, bel in dsp_bels}}
    _pin_dx_list = {_pin_dx_list!r}
    _pin_dy_bases = {_pin_dy_bases!r}
    _pin_cols = {_pin_cols}
    _pin_chain = {_pin_chain}
    _pin_re = re.compile({_pin_col_re!r})
    pinned_dsps = 0
    for cname_obj in compute_dsp_cells:
        _m = _pin_re.search(str(cname_obj))
        assert _m, f"dsp_pin_grid regex failed to match DSP cell: {{cname_obj}}"
        gc, gk = int(_m.group(1)), int(_m.group(2))
        assert 0 <= gc < _pin_cols and 0 <= gk < _pin_chain, f"DSP index out of range for {{cname_obj}}: gc={{gc}}, gk={{gk}}"
        dx = _pin_dx_list[gc % len(_pin_dx_list)]
        dy = _pin_dy_bases[gc // len(_pin_dx_list)] + gk
        assert (dx, dy) in _dsp_xy_set, f"Pinned DSP site missing from device: DSP48_X{{dx}}Y{{dy}} for {{cname_obj}}"
        if IS_HIMBAECHEL:
            ctx.cells[cname_obj].setAttr("LOC", f"DSP48_X{{dx}}Y{{dy}}")
        else:
            ctx.cells[cname_obj].setAttr("BEL", str(_dsp_xy_to_bel[(dx, dy)]))
        pinned_dsps += 1
    assert pinned_dsps == _pin_cols * _pin_chain == len(compute_dsp_cells), (
        f"dsp_pin_grid mismatch: pinned={{pinned_dsps}}, expected={{_pin_cols * _pin_chain}}, cells={{len(compute_dsp_cells)}}"
    )
    print(f"PRE_PLACE_PINNED_COMPUTE_DSPS={{pinned_dsps}} (cols={{_pin_cols}} x chain={{_pin_chain}})", flush=True)
print(f"PRE_PLACE_COMPUTE_DSP_COUNT={{len(compute_dsp_cells)}}", flush=True)
"""
    else:
        dsp_section = f"""
if compute_dsp_cells:
    ctx.createRectangularRegion("compute_dsp_region", 0, 0, -1, -1)
    n_cdsp = 0
    for dx, dy, bel in dsp_bels:
        if {dsp_dx0} <= dx <= {dsp_dx1} and {dsp_dy0} <= dy <= {dsp_dy1}:
            call_region_api(ctx.addBelToRegion, ("compute_dsp_region", bel), ("compute_dsp_region", str(bel)), "addBelToRegion")
            n_cdsp += 1
    assert n_cdsp >= len(compute_dsp_cells), f"Insufficient compute_dsp_region DSP48E1 sites: {{n_cdsp}} < {{len(compute_dsp_cells)}}"
    for cname_obj in compute_dsp_cells:
        call_region_api(ctx.constrainCellToRegion, (str(cname_obj), "compute_dsp_region"), (cname_obj, "compute_dsp_region"), "constrainCellToRegion")
    print(f"PRE_PLACE_REGION compute_dsp_region: dx={dsp_dx0}..{dsp_dx1} dy={dsp_dy0}..{dsp_dy1} dsp_sites={{n_cdsp}} constrained={{len(compute_dsp_cells)}}", flush=True)
print(f"PRE_PLACE_COMPUTE_DSP_COUNT={{len(compute_dsp_cells)}}", flush=True)
"""

    csr_cfg = manifest.get("csr_region")
    smbus_cfg = manifest.get("smbus_region")
    enable_any = bool(manifest["enable_ch0"] or manifest["enable_ch1"] or manifest["enable_axis"])
    comp_box = (33, 161, 48, 189)
    csr_box = (49, 161, 87, 239)
    smbus_box = (0, 190, 32, 239)
    if enable_any or fp_cfg or csr_cfg:
        old_comp_reg = 'apply_region("compute_region",   "compute",   33,  161, 48,     189, 3.0)'
        if fp_cfg:
            comp_box = (int(fp_cfg["x0"]), int(fp_cfg["y0"]), int(fp_cfg["x1"]), int(fp_cfg["y1"]))
            new_comp_reg = (
                f'apply_region("compute_region",   "compute",   {comp_box[0]},  {comp_box[1]}, '
                f'{comp_box[2]},     {comp_box[3]}, {float(fp_cfg.get("min_factor", 1.5))})'
            )
        else:
            comp_box = (33, 140, 87, 199)
            new_comp_reg = 'apply_region("compute_region",   "compute",   33,  140, 87,     199, 1.5)'
        old_csr_reg = 'apply_region("csr_region",       "csr",       49,  161, 87,     239, 3.0)'
        if csr_cfg:
            csr_box = (int(csr_cfg["x0"]), int(csr_cfg["y0"]), int(csr_cfg["x1"]), int(csr_cfg["y1"]))
            new_csr_reg = (
                f'apply_region("csr_region",       "csr",       {csr_box[0]},  {csr_box[1]}, '
                f'{csr_box[2]},     {csr_box[3]}, {float(csr_cfg.get("min_factor", 2.0))})'
            )
        else:
            csr_box = (49, 200, 87, 255)
            new_csr_reg = 'apply_region("csr_region",       "csr",       49,  200, 87,     255, 2.0)'
        if dpr_mode:
            new_comp_reg = (
                "if not DPR_MODE:\n"
                f"    {new_comp_reg}\n"
                "else:\n"
                '    print(f"PRE_PLACE_DPR_SKIP compute_region -> delegated to $PR_WINDOW {PR_WINDOW}", flush=True)'
            )
        if old_comp_reg in src:
            src = src.replace(old_comp_reg, new_comp_reg, 1)
        if old_csr_reg in src:
            src = src.replace(old_csr_reg, new_csr_reg, 1)

    if smbus_cfg:
        old_smbus_reg = 'apply_region("smbus_region",     "smbus",     0,   190, 32,     239, 3.0)'
        smbus_box = (int(smbus_cfg["x0"]), int(smbus_cfg["y0"]), int(smbus_cfg["x1"]), int(smbus_cfg["y1"]))
        new_smbus_reg = (
            f'apply_region("smbus_region",     "smbus",     {smbus_box[0]},   {smbus_box[1]}, '
            f'{smbus_box[2]},     {smbus_box[3]}, {float(smbus_cfg.get("min_factor", 3.0))})'
        )
        if old_smbus_reg in src:
            src = src.replace(old_smbus_reg, new_smbus_reg, 1)

    ch0_cfg = manifest.get("ch0_region")
    ch0_box = (0, 20, 63, 139)
    c0_sys_y1 = 139
    if ch0_cfg:
        ch0_x0 = int(ch0_cfg["x0"])
        ch0_y0 = int(ch0_cfg["y0"])
        ch0_x1 = int(ch0_cfg["x1"])
        ch0_y1 = int(ch0_cfg["y1"])
        ch0_mf = float(ch0_cfg.get("min_factor", 2.2))
        old_pick = 'ch0_x1 = pick_x1("ch0", 20, 139, 55, 88, ch_min_factor)'
        old_apply = 'apply_region("ch0_region",       "ch0",       0,   20,  ch0_x1, 139, ch_min_factor)'
        if old_pick not in src:
            raise ValueError("Template missing expected ch0_x1 pick_x1 line")
        if old_apply not in src:
            raise ValueError("Template missing expected ch0_region apply_region line")
        src = src.replace(old_pick, f"ch0_x1 = {ch0_x1}", 1)
        src = src.replace(
            old_apply,
            f'apply_region("ch0_region",       "ch0",       {ch0_x0},   {ch0_y0},  ch0_x1, {ch0_y1}, {ch0_mf})',
            1,
        )
        ch0_box = (ch0_x0, ch0_y0, ch0_x1, ch0_y1)
        c0_sys_y1 = max(139, ch0_y1)

    ch0_bram_cfg = manifest.get("ch0_bram_region")
    ch1_bram_cfg = manifest.get("ch1_bram_region")
    if ch0_bram_cfg or ch1_bram_cfg:
        ch0_bram_bx = tuple(int(v) for v in ch0_bram_cfg["bx"]) if ch0_bram_cfg else (0, 1, 2)
        ch0_bram_sy0 = int(ch0_bram_cfg["sy0"]) if ch0_bram_cfg else 20
        ch0_bram_sy1 = int(ch0_bram_cfg["sy1"]) if ch0_bram_cfg else 139
        ch0_bram_min = int(ch0_bram_cfg.get("min_sites", 16)) if ch0_bram_cfg else 24
        ch1_bram_bx = tuple(int(v) for v in ch1_bram_cfg["bx"]) if ch1_bram_cfg else (0, 1, 2)
        ch1_bram_sy0 = int(ch1_bram_cfg["sy0"]) if ch1_bram_cfg else 260
        ch1_bram_sy1 = int(ch1_bram_cfg["sy1"]) if ch1_bram_cfg else 379
        ch1_bram_min = int(ch1_bram_cfg.get("min_sites", 16)) if ch1_bram_cfg else 24
        old_bram_loop = """for rname, c_list, sy_min, sy_max in (
    ("ch0_bram_region", ch0_bram_cells, 20, 139),
    ("ch1_bram_region", ch1_bram_cells, 260, 379),
):
    ctx.createRectangularRegion(rname, 0, 0, -1, -1)
    n_b36 = 0
    for bx, by, sy_lo, sy_hi, bel in ramb36_bels:
        if bx in (0, 1, 2) and sy_lo >= sy_min and sy_hi <= sy_max:
            call_region_api(ctx.addBelToRegion, (rname, bel), (rname, str(bel)), "addBelToRegion")
            if str(ctx.getBelType(bel)) in ("RAMB36E1_RAMB36E1", "RAMB36E1"):
                n_b36 += 1
    assert n_b36 >= 24, f"Insufficient {rname} sites: ramb36={n_b36}"
    for cname_obj in c_list:
        call_region_api(ctx.constrainCellToRegion, (str(cname_obj), rname), (cname_obj, rname), "constrainCellToRegion")
    print(f"PRE_PLACE_REGION {rname}: bx in (0,1,2) sy={sy_min}..{sy_max} ramb36_sites={n_b36} constrained={len(c_list)}", flush=True)"""
        if old_bram_loop not in src:
            raise ValueError("Template missing expected ch0/ch1 bram_region loop")
        new_bram_loop = f"""for rname, c_list, bx_tup, sy_min, sy_max, min_sites in (
    ("ch0_bram_region", ch0_bram_cells, {ch0_bram_bx!r}, {ch0_bram_sy0}, {ch0_bram_sy1}, {ch0_bram_min}),
    ("ch1_bram_region", ch1_bram_cells, {ch1_bram_bx!r}, {ch1_bram_sy0}, {ch1_bram_sy1}, {ch1_bram_min}),
):
    ctx.createRectangularRegion(rname, 0, 0, -1, -1)
    n_b36 = 0
    for bx, by, sy_lo, sy_hi, bel in ramb36_bels:
        if bx in bx_tup and sy_lo >= sy_min and sy_hi <= sy_max:
            call_region_api(ctx.addBelToRegion, (rname, bel), (rname, str(bel)), "addBelToRegion")
            if str(ctx.getBelType(bel)) in ("RAMB36E1_RAMB36E1", "RAMB36E1"):
                n_b36 += 1
    assert n_b36 >= min_sites, f"Insufficient {{rname}} sites: ramb36={{n_b36}} < {{min_sites}}"
    for cname_obj in c_list:
        call_region_api(ctx.constrainCellToRegion, (str(cname_obj), rname), (cname_obj, rname), "constrainCellToRegion")
    print(f"PRE_PLACE_REGION {{rname}}: bx in {{bx_tup}} sy={{sy_min}}..{{sy_max}} ramb36_sites={{n_b36}} constrained={{len(c_list)}}", flush=True)"""
        src = src.replace(old_bram_loop, new_bram_loop, 1)

    # Compile-time pairwise slice-region overlap guard
    slice_regions = {
        "compute_region": comp_box,
        "csr_region": csr_box,
        "ch0_region": ch0_box,
        "ch1_region": (0, 260, 63, 379),
        "smbus_region": smbus_box,
        "dma_sys_region": (88, 175, 113, 260),
        "dma_125m_region": (114, 165, 147, 275),
        "pcie_user_region": (148, 186, 169, 243),
        "pipe_region": (170, 200, 189, 290),
    }
    c0_sys_cfg = manifest.get("c0_sock_sys_region")
    if c0_sys_cfg:
        c0_sys_box = (int(c0_sys_cfg["x0"]), int(c0_sys_cfg["y0"]), int(c0_sys_cfg["x1"]), int(c0_sys_cfg["y1"]))
        c0_sys_mf = float(c0_sys_cfg.get("min_factor", 2.0))
    else:
        c0_sys_box = (ch0_box[2] + 1, 60, 87, c0_sys_y1)
        c0_sys_mf = 2.0
    c0_sbram_cfg = manifest.get("c0_sock_bram_region")
    c0_sbram_bx = tuple(int(v) for v in c0_sbram_cfg["bx"]) if c0_sbram_cfg else (3, 4, 5)
    c0_sbram_sy0 = int(c0_sbram_cfg["sy0"]) if c0_sbram_cfg else 80
    c0_sbram_sy1 = int(c0_sbram_cfg["sy1"]) if c0_sbram_cfg else 184
    c0_sys_apply = (
        f'apply_region("c0_sock_sys_region", "c0_sock_sys", {c0_sys_box[0]}, {c0_sys_box[1]}, {c0_sys_box[2]}, {c0_sys_box[3]}, {c0_sys_mf})'
        if c0_sys_cfg
        else f'apply_region("c0_sock_sys_region", "c0_sock_sys", ch0_x1 + 1, 60, 87, {c0_sys_y1}, 2.0)'
    )
    if manifest["enable_ch0"]:
        slice_regions["c0_sock_sys_region"] = c0_sys_box
    if dpr_mode:
        slice_regions.pop("compute_region", None)
    if manifest["enable_ch1"]:
        slice_regions["c1_sock_sys_region"] = (64, 260, 87, 339)

    def _rects_overlap(a, b):
        return a[0] <= b[2] and b[0] <= a[2] and a[1] <= b[3] and b[1] <= a[3]

    rnames = list(slice_regions.keys())
    for i in range(len(rnames)):
        for j in range(i + 1, len(rnames)):
            na, nb = rnames[i], rnames[j]
            if na in ("compute_region", "csr_region", "smbus_region", "ch0_region") or nb in ("compute_region", "csr_region", "smbus_region", "ch0_region"):
                if _rects_overlap(slice_regions[na], slice_regions[nb]):
                    raise ValueError(
                        f"Floorplan slice-region overlap between {na}={slice_regions[na]} "
                        f"and {nb}={slice_regions[nb]} for kernel {manifest['name']}"
                    )

    # 5. Append channel-split CDC BRAM, compute BRAM, and compute DSP placement regions
    dpr_header = (
        f"DPR_MODE = {dpr_mode!r}\n"
        f"PR_WINDOW = {pr_window!r}\n"
        f"PR_CELLS_PREFIX = 'u_compute_zone.'\n"
        if dpr_mode
        else ""
    )
    header = (
        f"# Auto-generated by tools/compose_soc.py for kernel '{manifest['name']}' "
        f"(v{manifest['version']}, license={manifest['license']})\n"
        + dpr_header
    )
    dsp_footer_block = (
        'if compute_dsp_cells:\n    print(f"PRE_PLACE_DPR_SKIP compute_dsp_region ({len(compute_dsp_cells)} cells) -> delegated to $PR_WINDOW {PR_WINDOW}", flush=True)'
        if dpr_mode
        else dsp_section
    )
    footer = f"""
def _apply_bram_subregion(rname, cells_list, bx_set, sy_min, sy_max):
    if not cells_list:
        return
    ctx.createRectangularRegion(rname, 0, 0, -1, -1)
    n_b36 = 0
    n_b18 = 0
    for bx, by, sy_lo, sy_hi, bel in ramb36_bels:
        if bx in bx_set and sy_lo >= sy_min and sy_hi <= sy_max:
            call_region_api(ctx.addBelToRegion, (rname, bel), (rname, str(bel)), "addBelToRegion")
            if str(ctx.getBelType(bel)) in ("RAMB36E1_RAMB36E1", "RAMB36E1"):
                n_b36 += 1
    for bx, by18, sy_lo, sy_hi, bel in ramb18_bels:
        if bx in bx_set and sy_lo >= sy_min and sy_hi <= sy_max:
            call_region_api(ctx.addBelToRegion, (rname, bel), (rname, str(bel)), "addBelToRegion")
            if str(ctx.getBelType(bel)) in ("RAMB18E1_RAMB18E1", "RAMB18E1"):
                n_b18 += 1
    req_r36 = sum(1 for cn in cells_list if "RAMB36" in str(ctx.cells[cn].type) or "RAMBFIFO36" in str(ctx.cells[cn].type))
    req_r18 = sum(1 for cn in cells_list if "RAMB18" in str(ctx.cells[cn].type))
    assert n_b36 >= req_r36, f"Insufficient {{rname}} RAMB36 sites: {{n_b36}} < {{req_r36}}"
    assert n_b18 >= req_r18, f"Insufficient {{rname}} RAMB18 sites: {{n_b18}} < {{req_r18}}"
    for cname_obj in cells_list:
        call_region_api(ctx.constrainCellToRegion, (str(cname_obj), rname), (cname_obj, rname), "constrainCellToRegion")
    print(f"PRE_PLACE_REGION {{rname}}: bx in {{sorted(bx_set)}} sy={{sy_min}}..{{sy_max}} r36={{n_b36}} (req {{req_r36}}) r18={{n_b18}} (req {{req_r18}}) constrained={{len(cells_list)}}", flush=True)

if reg_cells.get("c0_sock_sys"):
    {c0_sys_apply}
if reg_cells.get("c1_sock_sys"):
    apply_region("c1_sock_sys_region", "c1_sock_sys", ch1_x1 + 1, 260, 87, 339, 2.0)

if compute_bram_cells:
    c0_sock_brams = [c for c in compute_bram_cells if "u_sock_c0_cdc" in str(c)]
    c1_sock_brams = [c for c in compute_bram_cells if "u_sock_c1_cdc" in str(c)]
    other_comp_brams = [c for c in compute_bram_cells if c not in c0_sock_brams and c not in c1_sock_brams]
    _apply_bram_subregion("c0_sock_bram_region", c0_sock_brams, {c0_sbram_bx!r}, {c0_sbram_sy0}, {c0_sbram_sy1})
    _apply_bram_subregion("c1_sock_bram_region", c1_sock_brams, (3, 4, 5), 190, 310)
    if not DPR_MODE:
        _apply_bram_subregion("compute_bram_region", other_comp_brams, {bram_bx!r}, {bram_sy0}, {bram_sy1})
    elif other_comp_brams:
        print(f"PRE_PLACE_DPR_SKIP compute_bram_region ({{len(other_comp_brams)}} cells) -> delegated to $PR_WINDOW {{PR_WINDOW}}", flush=True)

{dsp_footer_block}
"""
    out_path.write_text(header + src + footer, encoding="utf-8", newline="\n")


def main() -> int:
    ap = argparse.ArgumentParser(description="Compose Compute Socket v1 SoC inputs from kernel.json")
    ap.add_argument("manifest", type=Path, help="Path to kernel.json manifest")
    ap.add_argument("--out-dir", type=Path, default=Path("generated"), help="Output directory")
    ap.add_argument(
        "--pre-place-template",
        type=Path,
        default=Path(__file__).resolve().parent.parent / "shell_v5" / "pre_place_shell_template.py",
        help="Path to shell pre-place template",
    )
    args = ap.parse_args()

    manifest_path = args.manifest.resolve()
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    missing = [k for k in REQUIRED_FIELDS if k not in manifest]
    if missing:
        raise ValueError(f"Manifest {manifest_path} missing required fields: {missing}")

    if not isinstance(manifest["rtl_files"], list) or not manifest["rtl_files"]:
        raise ValueError("Manifest rtl_files must be a non-empty list")

    kdir = manifest_path.parent
    resolved_rtl: list[str] = []
    for rel in manifest["rtl_files"]:
        p = (kdir / rel).resolve()
        if not p.is_file():
            raise FileNotFoundError(f"Kernel RTL file not found: {p}")
        resolved_rtl.append(str(p))

    out_dir = args.out_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    en_ch0 = 1 if manifest["enable_ch0"] else 0
    en_ch1 = 1 if manifest["enable_ch1"] else 0
    en_axis = 1 if manifest["enable_axis"] else 0
    clk_khz = int(round(float(manifest["target_clk_mhz"]) * 1000.0))

    vh_text = (
        "// Auto-generated by tools/compose_soc.py - do not edit manually\n"
        "`ifndef SOCKET_CONFIG_VH\n"
        "`define SOCKET_CONFIG_VH\n"
        f"`define SOCK_ENABLE_CH0 {en_ch0}\n"
        f"`define SOCK_ENABLE_CH1 {en_ch1}\n"
        f"`define SOCK_ENABLE_AXIS {en_axis}\n"
        f"`define SOCK_TARGET_CLK_KHZ {clk_khz}\n"
        f'`define SOCK_KERNEL_NAME "{manifest["name"]}"\n'
        "`endif\n"
    )
    repo_root = Path(__file__).resolve().parent.parent

    def _rel_or_abs(p: Path) -> str:
        try:
            return p.relative_to(repo_root).as_posix()
        except ValueError:
            return str(p)

    frontend = str(manifest.get("frontend", "verilog")).strip().lower()
    if frontend not in ("verilog", "slang"):
        raise ValueError(f"Unsupported manifest frontend {frontend!r} (expected 'verilog' or 'slang')")
    sv_std = str(manifest.get("sv_std", "1800-2023")).strip()
    sv_top = str(manifest.get("sv_top", "compute_kernel_top")).strip()
    sv_includes_raw = manifest.get("sv_includes", [])
    if not isinstance(sv_includes_raw, list):
        raise ValueError("Manifest sv_includes must be a list")
    sv_includes_rel: list[str] = []
    for inc in sv_includes_raw:
        inc_p = (kdir / inc).resolve()
        if not inc_p.is_dir():
            raise FileNotFoundError(f"Kernel SV include dir not found: {inc_p}")
        sv_includes_rel.append(_rel_or_abs(inc_p))
    sv_defines = [str(x) for x in manifest.get("sv_defines", [])]
    slang_flags = [str(x) for x in manifest.get("slang_flags", [])]
    rtl_files_rel = [_rel_or_abs(Path(p)) for p in resolved_rtl]
    out_dir_rel = _rel_or_abs(out_dir)

    dpr_mode = bool(manifest.get("dpr_mode", False))
    pr_window = None
    if dpr_mode:
        raw_win = manifest.get("pr_window")
        if not isinstance(raw_win, list) or len(raw_win) != 4:
            raise ValueError(f"dpr_mode requires manifest pr_window=[x0,y0,x1,y1], got {raw_win!r}")
        pr_window = [int(v) for v in raw_win]
        dec_mode = int(manifest.get("dpr_decoupler_mode", 0))
        if dec_mode not in (0, 1, 2):
            raise ValueError(f"Unsupported dpr_decoupler_mode {dec_mode!r} (expected 0, 1, or 2)")
        fw_cfg = manifest.get("dpr_firewall")
        dpr_defs = [
            "`define SOCK_DPR_MODE 1",
            f"`define SOCK_PR_WIN_X0 {pr_window[0]}",
            f"`define SOCK_PR_WIN_Y0 {pr_window[1]}",
            f"`define SOCK_PR_WIN_X1 {pr_window[2]}",
            f"`define SOCK_PR_WIN_Y1 {pr_window[3]}",
            f"`define SOCK_PR_DEC_MODE {dec_mode}",
        ]
        if fw_cfg is not None:
            if not isinstance(fw_cfg, dict):
                raise ValueError(f"dpr_firewall must be a dict, got {fw_cfg!r}")
            for req_fw in ("half", "row", "col_min", "col_max"):
                if req_fw not in fw_cfg:
                    raise ValueError(f"dpr_firewall missing required key {req_fw!r}")
            fw_half = int(fw_cfg["half"])
            fw_row = int(fw_cfg["row"])
            fw_cmin = int(fw_cfg["col_min"])
            fw_cmax = int(fw_cfg["col_max"])
            fw_abt1 = 1 if fw_cfg.get("allow_bt1", 0) else 0
            fw_b1min = int(fw_cfg.get("bt1_col_min", 0))
            fw_b1max = int(fw_cfg.get("bt1_col_max", 0))
            dpr_defs.extend([
                f"`define SOCK_ICAP_HALF {fw_half}",
                f"`define SOCK_ICAP_ROW {fw_row}",
                f"`define SOCK_ICAP_COL_MIN {fw_cmin}",
                f"`define SOCK_ICAP_COL_MAX {fw_cmax}",
                f"`define SOCK_ICAP_ALLOW_BT1 {fw_abt1}",
                f"`define SOCK_ICAP_BT1_COL_MIN {fw_b1min}",
                f"`define SOCK_ICAP_BT1_COL_MAX {fw_b1max}",
            ])
        vh_text = vh_text.replace(
            "`endif\n",
            "\n".join(dpr_defs) + "\n`endif\n",
            1,
        )
    frontend_meta = {
        "frontend": frontend,
        "sv_std": sv_std,
        "sv_top": sv_top,
        "rtl_files_rel": rtl_files_rel,
        "sv_includes_rel": sv_includes_rel,
        "sv_defines": sv_defines,
        "slang_flags": slang_flags,
    }
    if dpr_mode:
        frontend_meta["dpr_mode"] = True
        frontend_meta["pr_window"] = pr_window
        frontend_meta["pr_cells_prefix"] = "u_compute_zone."
    if frontend == "slang":
        parts = ["read_slang", "--std", sv_std, "--top", sv_top, "-I", "contract", "-I", out_dir_rel]
        for inc_r in sv_includes_rel:
            parts.extend(["-I", inc_r])
        for df in sv_defines:
            parts.extend(["-D", df])
        parts.extend(slang_flags)
        parts.extend(rtl_files_rel)
        read_ys = " ".join(parts) + "\n"
    else:
        inc_args = [f"-I{out_dir_rel}", "-Icontract"] + [f"-I{r}" for r in sv_includes_rel]
        def_args = [f"-D{df}" for df in sv_defines]
        read_ys = " ".join(["read_verilog", "-sv"] + inc_args + def_args + rtl_files_rel) + "\n"

    (out_dir / "socket_config.vh").write_text(vh_text, encoding="utf-8", newline="\n")
    (out_dir / "kernel_rtl.list").write_text("\n".join(resolved_rtl) + "\n", encoding="utf-8", newline="\n")
    (out_dir / "kernel_frontend.json").write_text(json.dumps(frontend_meta, indent=2) + "\n", encoding="utf-8", newline="\n")
    (out_dir / "kernel_read.ys").write_text(read_ys, encoding="utf-8", newline="\n")
    if dpr_mode:
        dpr_cfg = {
            "dpr_mode": True,
            "pr_window": pr_window,
            "dpr_decoupler_mode": int(manifest.get("dpr_decoupler_mode", 0)),
            "dpr_firewall": manifest.get("dpr_firewall"),
            "pr_cells_prefix": "u_compute_zone.",
            "static_cdc_prefixes": [
                "u_sock_csr_cdc",
                "u_sock_c0_cdc",
                "u_sock_c1_cdc",
                "u_sock_axis_cdc",
                "u_pr_decoupler",
            ],
            "nextpnr_pr_args": [
                "-o",
                f"pr-window={pr_window[0]},{pr_window[1]},{pr_window[2]},{pr_window[3]}",
                "-o",
                "pr-cells=u_compute_zone.",
            ],
        }
        (out_dir / "dpr_config.json").write_text(json.dumps(dpr_cfg, indent=2) + "\n", encoding="utf-8", newline="\n")

    if args.pre_place_template.is_file():
        _generate_pre_place(args.pre_place_template, out_dir / "pre_place_socket_gen.py", manifest)
    else:
        print(f"WARNING: template {args.pre_place_template} not found; skipping pre_place_socket_gen.py", file=sys.stderr)

    print(
        f"COMPOSED {manifest['name']} v{manifest['version']} "
        f"(ch0={en_ch0}, ch1={en_ch1}, axis={en_axis}, clk={manifest['target_clk_mhz']} MHz, "
        f"fe={frontend}, rtl={len(resolved_rtl)} files, license={manifest['license']}) -> {out_dir}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
