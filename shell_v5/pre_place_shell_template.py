# Pre-place hook for Rung-5 (pcie_x8_gen2_dual_ddr3_800_ecc_dma_soc) with nextpnr-xilinx 45a986b:
# 1) Pin $PACKER_GND_DRV and $PACKER_VCC_DRV to col-0 PSEUDO_GND/PSEUDO_VCC BELs.
# 2) Pin MMCME2_ADV to BOTTOM-half MMCME2_ADV_X0Y3/MMCME2_ADV.
# 3) Pin the 8 pcie_brams_tx/rx RAMB36E1 cells directly adjacent to PCIE_BOT_X279Y219
#    (exact 8 FASM tiles: BRAM_L_X108Y200..220 and BRAM_L_X114Y190/195/225) so DMA BRAMs
#    cannot displace them and Stage-3 split BRAM patching targets them cleanly.
# 4) Apply 8-region non-overlapping spatial floorplanning (ch0, ch1, smbus, compute,
#    csr, dma_sys, pcie_user, pipe) + dma_bram_region (22 u_dma BRAMs) using
#    JSON+ctx.nets graph propagation and data-port-only cluster consistency.

import json
import re
from collections import Counter, defaultdict

gnd_bel = None
vcc_bel = None
mmcm_bel = None
bufg_site_to_bel = {}
BUFG_PIN_MAP = {
    "clk_wiz_inst.clkout1_buf": "BUFGCTRL_X0Y0",
    "clk_wiz_inst.clkout2_buf": "BUFGCTRL_X0Y5",
    "clk_wiz_inst.clkout3_buf": "BUFGCTRL_X0Y6",
    "clk_wiz_inst.clkout4_buf": "BUFGCTRL_X0Y7",
    "u_pcie_x8.in_module_mmcm.pipe_clock_i.dclk_i_bufg.dclk_i": "BUFGCTRL_X0Y10",
    "u_pcie_x8.in_module_mmcm.pipe_clock_i.pclk_i1_bufgctrl.pclk_i1": "BUFGCTRL_X0Y11",
    "u_pcie_x8.in_module_mmcm.pipe_clock_i.userclk1_i1.usrclk1_i1": "BUFGCTRL_X0Y15",
    "u_pcie_x8.in_module_mmcm.pipe_clock_i.userclk2_bufg.usrclk2_i1": "BUFGCTRL_X0Y13",
}
TARGET_BUFG_SITES = set(BUFG_PIN_MAP.values())
gtx_common_site_to_bel = {}
GTX_COMMON_PIN_MAP = {
    "u_pcie_x8.pipe_wrapper_i.g_q115_common.gtxe2_common_q115": "GTXE2_COMMON_X0Y4",
    "u_pcie_x8.pipe_wrapper_i.gtxe2_common_q116": "GTXE2_COMMON_X0Y5",
}
TARGET_GTX_COMMON_SITES = set(GTX_COMMON_PIN_MAP.values())
target_sites = [
    "RAMB36_X10Y42",
    "RAMB36_X10Y41",
    "RAMB36_X10Y43",
    "RAMB36_X10Y40",
    "RAMB36_X10Y44",
    "RAMB36_X11Y39",
    "RAMB36_X11Y45",
    "RAMB36_X11Y38",
]
PINNED_RAMB36_XY = {
    (10, 40),
    (10, 41),
    (10, 42),
    (10, 43),
    (10, 44),
    (11, 38),
    (11, 39),
    (11, 45),
}
site_to_bel = {}

import os as _os_env
TILE_BEL_RE = re.compile(r"^X(\d+)Y(\d+)/([^.]+)\.(.+)$")
SLICE_RE = re.compile(r"^SLICE_X(\d+)Y(\d+)/(.+)$")
RAMB36_RE = re.compile(r"^RAMB36_X(\d+)Y(\d+)/(.+)$")
RAMB18_RE = re.compile(r"^RAMB18_X(\d+)Y(\d+)/(.+)$")
LOCAL_SLICE_RE = re.compile(r"^SLICE_X([01])Y0$")
LOCAL_R18_RE = re.compile(r"^RAMB18_X0Y([01])$")
SITE_XY_RE = re.compile(r"^[A-Z0-9_]+_X(\d+)Y(\d+)$")
slice_bels = []   # (x, y, is_lut, is_ff, bel_obj)
ramb36_bels = []  # (bx, by, sy_lo, sy_hi, bel_obj)
ramb18_bels = []  # (bx, by18, sy_lo, sy_hi, bel_obj)
dsp_bels = []     # (dx, dy, bel_obj)

all_bels = list(ctx.getBels())
IS_HIMBAECHEL = any(TILE_BEL_RE.match(str(b)) for b in all_bels[:256])
tg_slices = {}
tg_ramb36 = {}
tg_ramb18 = {}
tg_dsp = {}
tg_all_sites = set()
if IS_HIMBAECHEL:
    tg_path = _os_env.environ.get("PRJXRAY_TILEGRID", "/prjxray-db/kintex7/xc7k480t/tilegrid.json")
    with open(tg_path, "r", encoding="utf-8") as _tgf:
        _tg = json.load(_tgf)
    for _tname, _tv in _tg.items():
        _gx, _gy = _tv["grid_x"], _tv["grid_y"]
        _sites = _tv.get("sites", {})
        if not _sites:
            continue
        tg_all_sites.update(_sites.keys())
        _sl = []
        _r18 = []
        _ds = []
        for _sn in _sites:
            _msx = SITE_XY_RE.match(_sn)
            if not _msx:
                continue
            _sx, _sy = int(_msx.group(1)), int(_msx.group(2))
            if _sn.startswith("SLICE_X"):
                _sl.append((_sx, _sy))
            elif _sn.startswith("RAMB36_X"):
                tg_ramb36[(_gx, _gy)] = (_sx, _sy)
            elif _sn.startswith("RAMB18_X"):
                _r18.append((_sx, _sy))
            elif _sn.startswith("DSP48_X"):
                _ds.append((_sx, _sy))
        if _sl:
            _sl.sort()
            assert len(_sl) == 2 and _sl[0][0] < _sl[1][0], f"Unexpected SLICE sites in {_tname}: {_sl}"
            tg_slices[(_gx, _gy)] = _sl
        if _r18:
            _r18.sort(key=lambda item: item[1])
            assert len(_r18) == 2 and _r18[0][1] < _r18[1][1], f"Unexpected RAMB18 sites in {_tname}: {_r18}"
            tg_ramb18[(_gx, _gy)] = _r18
        if _ds:
            _ds.sort(key=lambda item: item[1])
            assert len(_ds) == 2 and _ds[0][1] < _ds[1][1], f"Unexpected DSP48 sites in {_tname}: {_ds}"
            tg_dsp[(_gx, _gy)] = _ds
    print(f"PRE_PLACE_MODE=HIMBAECHEL tilegrid={tg_path} slices={len(tg_slices)} ramb36={len(tg_ramb36)} dsp={len(tg_dsp)}", flush=True)
else:
    print("PRE_PLACE_MODE=LEGACY_45A986B", flush=True)

for bel in all_bels:
    bt = str(ctx.getBelType(bel))
    bs = str(bel)
    if bt == "PSEUDO_GND" and gnd_bel is None:
        gnd_bel = bs
    elif bt == "PSEUDO_VCC" and vcc_bel is None:
        vcc_bel = bs
    elif IS_HIMBAECHEL:
        mt = TILE_BEL_RE.match(bs)
        if not mt:
            continue
        gx, gy = int(mt.group(1)), int(mt.group(2))
        lsite, suf = mt.group(3), mt.group(4)
        if lsite.startswith("SLICE_"):
            mls = LOCAL_SLICE_RE.match(lsite)
            if mls and (gx, gy) in tg_slices:
                x, y = tg_slices[(gx, gy)][int(mls.group(1))]
                slice_bels.append((x, y, suf.endswith("6LUT"), suf.endswith("FF"), bel))
        elif lsite == "RAMB36_X0Y0" and bt in ("RAMB36E1_RAMB36E1", "RAMBFIFO36E1_RAMBFIFO36E1", "FIFO36E1_FIFO36E1"):
            if (gx, gy) in tg_ramb36:
                bx, by = tg_ramb36[(gx, gy)]
                ramb36_bels.append((bx, by, 5 * by, 5 * by + 4, bel))
        elif lsite.startswith("RAMB18_X0Y") and bt in ("RAMB18E1_RAMB18E1", "FIFO18E1_FIFO18E1"):
            ml18 = LOCAL_R18_RE.match(lsite)
            if ml18 and (gx, gy) in tg_ramb18:
                bx, by18 = tg_ramb18[(gx, gy)][int(ml18.group(1))]
                sy_lo = (by18 // 2) * 5
                ramb18_bels.append((bx, by18, sy_lo, sy_lo + 4, bel))
        elif lsite.startswith("DSP48_X0Y") and bt == "DSP48E1_DSP48E1":
            if (gx, gy) in tg_dsp:
                idx = 0 if lsite.endswith("Y0") else 1
                dx, dy = tg_dsp[(gx, gy)][idx]
                dsp_bels.append((dx, dy, bel))
    elif bt == "MMCME2_ADV_MMCME2_ADV" and bs.startswith("MMCME2_ADV_X0Y3/"):
        mmcm_bel = bs
    elif bs.endswith("/BUFGCTRL"):
        b_site = bs.split("/", 1)[0]
        if b_site in TARGET_BUFG_SITES:
            bufg_site_to_bel[b_site] = bs
    elif bs.startswith("GTXE2_COMMON_") and bs.endswith("/GTXE2_COMMON"):
        g_site = bs.split("/", 1)[0]
        if g_site in TARGET_GTX_COMMON_SITES:
            gtx_common_site_to_bel[g_site] = bs
    else:
        m36 = RAMB36_RE.match(bs)
        if m36:
            bx = int(m36.group(1))
            by = int(m36.group(2))
            ramb36_bels.append((bx, by, 5 * by, 5 * by + 4, bel))
            if "RAMB36" in bt or "RAMBFIFO36" in bt:
                for ts in target_sites:
                    if bs.startswith(ts + "/"):
                        if ts not in site_to_bel or "RAMB36E1" in bs:
                            site_to_bel[ts] = bs
            continue
        m18 = RAMB18_RE.match(bs)
        if m18:
            bx = int(m18.group(1))
            by18 = int(m18.group(2))
            sy_lo = (by18 // 2) * 5
            ramb18_bels.append((bx, by18, sy_lo, sy_lo + 4, bel))
            continue
        ms = SLICE_RE.match(bs)
        if ms:
            x = int(ms.group(1))
            y = int(ms.group(2))
            suf = ms.group(3)
            slice_bels.append((x, y, suf.endswith("6LUT"), suf.endswith("FF"), bel))
        elif bs.startswith("DSP48_X") and bs.endswith("/DSP48E1"):
            _mdsp = SITE_XY_RE.match(bs.split("/", 1)[0])
            if _mdsp:
                dsp_bels.append((int(_mdsp.group(1)), int(_mdsp.group(2)), bel))

assert gnd_bel and vcc_bel, f"Failed to find PSEUDO_GND/VCC BELs: {gnd_bel}, {vcc_bel}"
if IS_HIMBAECHEL:
    mmcm_bel = "MMCME2_ADV_X0Y3"
    assert mmcm_bel in tg_all_sites, f"Missing {mmcm_bel} in tilegrid"
    missing_bufgs = [s for s in sorted(TARGET_BUFG_SITES) if s not in tg_all_sites]
    assert not missing_bufgs, f"Missing target BUFGCTRL sites in tilegrid: {missing_bufgs}"
    missing_gtx_common = [s for s in sorted(TARGET_GTX_COMMON_SITES) if s not in tg_all_sites]
    assert not missing_gtx_common, f"Missing target GTXE2_COMMON sites in tilegrid: {missing_gtx_common}"
    missing_sites = [ts for ts in target_sites if ts not in tg_all_sites]
    assert not missing_sites, f"Missing target RAMB36 sites in tilegrid: {missing_sites}"
    bufg_site_to_bel = {s: s for s in TARGET_BUFG_SITES}
    gtx_common_site_to_bel = {s: s for s in TARGET_GTX_COMMON_SITES}
    site_to_bel = {ts: ts for ts in target_sites}
else:
    assert mmcm_bel, "Failed to find MMCME2_ADV_X0Y3 BEL"
    missing_bufgs = [s for s in sorted(TARGET_BUFG_SITES) if s not in bufg_site_to_bel]
    assert not missing_bufgs, f"Missing target BUFGCTRL BELs: {missing_bufgs}"
    missing_gtx_common = [s for s in sorted(TARGET_GTX_COMMON_SITES) if s not in gtx_common_site_to_bel]
    assert not missing_gtx_common, f"Missing target GTXE2_COMMON BELs: {missing_gtx_common}"
    missing_sites = [ts for ts in target_sites if ts not in site_to_bel]
    if missing_sites:
        samples = [str(b) for b in ctx.getBels() if "RAMB36" in str(ctx.getBelType(b))][:10]
        raise AssertionError(f"Missing target RAMB36 BELs {missing_sites}; samples={samples}")

pinned_const = 0
pinned_mmcm = 0
pinned_bufg = 0
pinned_gtx_common = 0
bram_cells = []
dma_bram_cells = []
for cname_obj, cell in ctx.cells:
    cn = str(cname_obj)
    ct_str = str(cell.type)
    if cn == "$PACKER_GND_DRV":
        cur_bel = str(cell.bel) if hasattr(cell, "bel") and cell.bel else ""
        if not (IS_HIMBAECHEL and cur_bel and cur_bel != "None"):
            cell.setAttr("BEL", gnd_bel)
        pinned_const += 1
        print(f"PRE_PLACE_CONSTRAINED_GND: {cur_bel if (IS_HIMBAECHEL and cur_bel and cur_bel != 'None') else gnd_bel}", flush=True)
    elif cn == "$PACKER_VCC_DRV":
        cur_bel = str(cell.bel) if hasattr(cell, "bel") and cell.bel else ""
        if not (IS_HIMBAECHEL and cur_bel and cur_bel != "None"):
            cell.setAttr("BEL", vcc_bel)
        pinned_const += 1
        print(f"PRE_PLACE_CONSTRAINED_VCC: {cur_bel if (IS_HIMBAECHEL and cur_bel and cur_bel != 'None') else vcc_bel}", flush=True)
    elif "MMCME2_ADV" in ct_str:
        cell.setAttr("LOC" if IS_HIMBAECHEL else "BEL", mmcm_bel)
        pinned_mmcm += 1
        print(f"PRE_PLACE_CONSTRAINED_MMCM: {cn} -> {mmcm_bel}", flush=True)
    elif cn in BUFG_PIN_MAP:
        b_bel = bufg_site_to_bel[BUFG_PIN_MAP[cn]]
        cell.setAttr("LOC" if IS_HIMBAECHEL else "BEL", b_bel)
        pinned_bufg += 1
        print(f"PRE_PLACE_CONSTRAINED_BUFG: {cn} -> {b_bel}", flush=True)
    elif cn in GTX_COMMON_PIN_MAP:
        g_site = GTX_COMMON_PIN_MAP[cn]
        g_bel = gtx_common_site_to_bel[g_site]
        cur_bel = str(cell.bel) if hasattr(cell, "bel") and cell.bel else ""
        has_cur = bool(cur_bel and cur_bel != "None")
        if has_cur:
            if IS_HIMBAECHEL:
                mt_g = TILE_BEL_RE.match(cur_bel)
                assert mt_g and (int(mt_g.group(1)), int(mt_g.group(2))) in (
                    (309, 185) if g_site == "GTXE2_COMMON_X0Y4" else (309, 133),
                ), f"Pre-bound GTXE2_COMMON mismatch for {cn}: {cur_bel} != {g_site}"
            else:
                assert cur_bel.startswith(g_site + "/"), f"Pre-bound GTXE2_COMMON mismatch for {cn}: {cur_bel} != {g_site}/*"
        else:
            cell.setAttr("LOC" if IS_HIMBAECHEL else "BEL", g_bel)
        pinned_gtx_common += 1
        print(f"PRE_PLACE_CONSTRAINED_GTX_COMMON: {cn} -> {cur_bel if has_cur else g_bel}", flush=True)
    elif ("pcie_brams_tx" in cn or "pcie_brams_rx" in cn) and "RAMB36" in ct_str:
        bram_cells.append((cn, cell))
    elif "RAMB36" in ct_str or "RAMBFIFO36" in ct_str or "RAMB18" in ct_str:
        dma_bram_cells.append(cname_obj)

assert pinned_const == 2, f"Expected 2 const drivers, got {pinned_const}"
assert pinned_mmcm == 1, f"Expected 1 MMCME2_ADV cell, got {pinned_mmcm}"
assert pinned_bufg == len(BUFG_PIN_MAP), f"Expected {len(BUFG_PIN_MAP)} CMT BUFGCTRL cells pinned, got {pinned_bufg}"
assert pinned_gtx_common == len(GTX_COMMON_PIN_MAP), f"Expected {len(GTX_COMMON_PIN_MAP)} GTXE2_COMMON cells pinned, got {pinned_gtx_common}"
bram_cells.sort(key=lambda item: item[0])
assert len(bram_cells) == 8, f"Expected 8 pcie_brams_tx/rx RAMB36E1 cells, got {len(bram_cells)}: {[c[0] for c in bram_cells]}"
assert len(dma_bram_cells) == 54, f"Expected 54 non-MIM BRAM cells (46 RAMB36 + 8 RAMB18), got {len(dma_bram_cells)}"

for (cn, cell), ts in zip(bram_cells, target_sites):
    bel_str = site_to_bel[ts]
    cell.setAttr("LOC" if IS_HIMBAECHEL else "BEL", bel_str)
    print(f"PRE_PLACE_CONSTRAINED_BRAM: {cn} -> {bel_str}", flush=True)

print("PRE_PLACE_X8_DUAL_DMA_OK: 2 const + 1 MMCM(X0Y3) + 8 CMT BUFGCTRL + 8 MIM RAMB36E1 pinned", flush=True)

# --- Step 4: 8-region spatial floorplanning ---
SKIP_TOKENS = ("clk", "CLK", "PACKER_GND", "PACKER_VCC", "sys_rst_n", "por_done", "reset_n", "bscan_")
COMB_JSON_TYPES = {"LUT1", "LUT2", "LUT3", "LUT4", "LUT5", "LUT6", "INV", "CARRY4", "MUXF7", "MUXF8"}
FF_JSON_TYPES = {"FDRE", "FDSE", "FDCE", "FDPE"}
FABRIC_TYPES = {"SLICE_LUTX", "SLICE_FFX", "CARRY4", "SELMUX2_1"}
CLK_PORTS = {"CK", "C", "CLK", "CLKIN", "CLKIN1"}
PRIORITY_REGIONS = {"pipe", "pcie_user", "smbus"}

with open("/work/build/top_x8_dual_dma.json", "r", encoding="utf-8") as f:
    jdata = json.load(f)
jmod = jdata["modules"]["ypcb_pcie_x8_dual_ddr3_800_dma_top"]
jcells = jmod["cells"]

b2n = defaultdict(list)
skip_bits = set()
for nn, nv in jmod.get("netnames", {}).items():
    is_skip = any(tok in nn for tok in SKIP_TOKENS)
    for b in nv.get("bits", []):
        if isinstance(b, int):
            b2n[b].append(nn)
            if is_skip:
                skip_bits.add(b)

# Resolve exact integer clock bit IDs directly from primitive ports (immune to netname aliasing)
pcie_cell = next(cv for cv in jcells.values() if cv.get("type") == "PCIE_2_1")
uclk_bit = pcie_cell["connections"]["USERCLK2"][0]
pclk_bit = pcie_cell["connections"]["PIPECLK"][0]
ctrl_hits = [cv for cn, cv in jcells.items() if "clk_wiz_inst.clkout1_buf" in cn and "O" in cv.get("connections", {})]
assert len(ctrl_hits) == 1, f"Expected 1 clkout1_buf, got {len(ctrl_hits)}"
ctrl_bit = ctrl_hits[0]["connections"]["O"][0]
d0_hits = [cv for cn, cv in jcells.items() if "u_bufg_clk200_0" in cn and "O" in cv.get("connections", {})]
assert len(d0_hits) == 1, f"Expected 1 u_bufg_clk200_0, got {len(d0_hits)}"
d0_bit = d0_hits[0]["connections"]["O"][0]
assert isinstance(d0_bit, int)
d1_hits = [cv for cn, cv in jcells.items() if "u_bufg_clk200_1" in cn and "O" in cv.get("connections", {})]
assert len(d1_hits) == 1, f"Expected 1 u_bufg_clk200_1, got {len(d1_hits)}"
d1_bit = d1_hits[0]["connections"]["O"][0]
assert isinstance(d1_bit, int)
d125_hits = [cv for cn, cv in jcells.items() if "dclk_i_bufg.dclk_i" in cn and "O" in cv.get("connections", {})]
assert len(d125_hits) == 1, f"Expected 1 dclk_i_bufg.dclk_i, got {len(d125_hits)}"
dma125_bit = d125_hits[0]["connections"]["O"][0]
assert isinstance(dma125_bit, int)
pipe_clk_bits = {pclk_bit}
for nn, nv in jmod.get("netnames", {}).items():
    if "PIPE_OOBCLK_IN" in nn or "PIPE_PCLK_IN" in nn:
        for b in nv.get("bits", []):
            if isinstance(b, int):
                pipe_clk_bits.add(b)
assert isinstance(uclk_bit, int) and isinstance(pclk_bit, int) and isinstance(ctrl_bit, int)
print(
    f"PRE_PLACE_CLK_BITS: uclk={uclk_bit} d125={dma125_bit} ctrl={ctrl_bit} pclk={pclk_bit} d0={d0_bit} d1={d1_bit} pipe_bits={sorted(pipe_clk_bits)}",
    flush=True,
)

def json_ff_clk_bit(cv):
    bs = cv.get("connections", {}).get("C", [])
    if bs and isinstance(bs[0], int):
        return bs[0]
    return -1

jbit_drv = {}
jbit_users = defaultdict(list)
for cn, cv in jcells.items():
    pdirs = cv.get("port_directions", {})
    for pn, bs in cv.get("connections", {}).items():
        if pn in CLK_PORTS:
            continue
        d = pdirs.get(pn)
        for b in bs:
            if not isinstance(b, int) or b in skip_bits:
                continue
            if d == "output":
                jbit_drv[b] = cn
            elif d == "input":
                jbit_users[b].append(cn)

json_owner = {}
for cn, cv in jcells.items():
    ct = cv.get("type", "")
    src = cv.get("attributes", {}).get("src", "")
    cbit = json_ff_clk_bit(cv) if ct in FF_JSON_TYPES else -1
    q_names = b2n.get(cv.get("connections", {}).get("Q", [None])[0], ()) if (ct in FF_JSON_TYPES and "rtl/" not in src) else ()
    if "u_ddr3_ch0_wrap" in cn:
        json_owner[cn] = "ch0"
    elif "u_ddr3_ch1_wrap" in cn:
        json_owner[cn] = "ch1"
    elif (
        "u_compute_zone" in cn
        or "compute_zone_anchor" in src
        or (ct in FF_JSON_TYPES and (cbit == d0_bit or cbit == d1_bit))
    ):
        json_owner[cn] = "compute"
    elif ct in ("GTXE2_CHANNEL", "GTXE2_COMMON") or cbit in pipe_clk_bits or "pipe_wrapper" in src:
        json_owner[cn] = "pipe"
    elif "u_axis_bridge" in cn or "axis128_250_to_256_125_bridge" in src or any(n.startswith("u_axis_bridge.") for n in q_names):
        if ct in FF_JSON_TYPES:
            if cbit == uclk_bit:
                json_owner[cn] = "pcie_user"
            elif cbit == dma125_bit:
                json_owner[cn] = "dma_125m"
    elif (
        "u_dma" in cn
        or "pcie_7s_bm_dma_128" in src
        or "dma_desc_queue" in src
        or any(
            n.startswith("u_dma.")
            or n.startswith("u_dmaq.")
            or n in (
                "dma_busy",
                "dma_done_sticky",
                "dma_err_bme_off",
                "dma_err_cpl",
                "dma_bme_live",
                "dma_inflight_tags",
                "dma_cycles",
                "dma_err_cnt",
            )
            for n in q_names
        )
    ):
        if ct in FF_JSON_TYPES:
            if cbit == dma125_bit:
                json_owner[cn] = "dma_125m"
            elif cbit == ctrl_bit:
                json_owner[cn] = "dma_sys"
            elif cbit == uclk_bit:
                json_owner[cn] = "pcie_user"
        # Do NOT seed u_dma BRAMs so CDC async FIFO BRAMs float cleanly between dma_sys and dma_125m
    elif "u_pcie_csr" in cn or "axis128_pcie_to_csr" in src or any(n.startswith("u_pcie_csr.") for n in q_names):
        if ct in FF_JSON_TYPES:
            if cbit == dma125_bit:
                json_owner[cn] = "dma_125m"
            elif cbit == ctrl_bit:
                json_owner[cn] = "csr"
    elif ct == "PCIE_2_1" or cbit == uclk_bit or any(t in src for t in ("pcie_7x_x8", "pcie_axi_", "pcie_tx_thrtl", "pcie_block_x8")):
        json_owner[cn] = "pcie_user"
    elif cbit == dma125_bit:
        json_owner[cn] = "dma_125m"
    elif "pcie_smbus_controller" in src or "u_pcie_smbus" in cn or any(n.startswith("u_pcie_smbus.") for n in q_names):
        json_owner[cn] = "smbus"
    elif "joint_soc_csr" in src or any(n.startswith("u_csr.") for n in q_names):
        json_owner[cn] = "csr"

for _ in range(8):
    changed = 0
    for cn, cv in jcells.items():
        if cn in json_owner or cv.get("type", "") not in COMB_JSON_TYPES:
            continue
        pdirs = cv.get("port_directions", {})
        nbr = Counter()
        for pn, bs in cv.get("connections", {}).items():
            if pn in CLK_PORTS:
                continue
            d = pdirs.get(pn)
            for b in bs:
                if not isinstance(b, int) or b in skip_bits:
                    continue
                if d == "input":
                    drv = jbit_drv.get(b)
                    if drv in json_owner:
                        nbr[json_owner[drv]] += 1
                elif d == "output":
                    for u in jbit_users.get(b, []):
                        if u in json_owner:
                            nbr[json_owner[u]] += 1
        if len(nbr) == 1:
            json_owner[cn] = next(iter(nbr))
            changed += 1
        elif nbr:
            top_o, top_c = nbr.most_common(1)[0]
            tot = sum(nbr.values())
            if top_o in PRIORITY_REGIONS and top_c * 2 >= tot:
                json_owner[cn] = top_o
                changed += 1
    if not changed:
        break

# Align any non-DDR COMB cell driving FF.D pin(s) of a single region to match that FF.D region
# (prevents 128-bit TX arbiter muxes from splitting across dma_uclk/pcie_core and breaking intra-slice packing)
ffd_aligned = 0
for cn, cv in jcells.items():
    if cv.get("type", "") not in COMB_JSON_TYPES:
        continue
    if "u_ddr3_ch0_wrap" in cn or "u_ddr3_ch1_wrap" in cn:
        continue
    pdirs = cv.get("port_directions", {})
    ffd_regs = set()
    for pn, bs in cv.get("connections", {}).items():
        if pdirs.get(pn) != "output":
            continue
        for b in bs:
            if not isinstance(b, int) or b in skip_bits:
                continue
            for u in jbit_users.get(b, ()):
                if u in json_owner and jcells[u].get("type", "") in FF_JSON_TYPES:
                    if b in jcells[u].get("connections", {}).get("D", ()):
                        ffd_regs.add(json_owner[u])
    if len(ffd_regs) == 1:
        r_d = next(iter(ffd_regs))
        if json_owner.get(cn) != r_d:
            json_owner[cn] = r_d
            ffd_aligned += 1
print(f"PRE_PLACE_FFD_ALIGNED={ffd_aligned}", flush=True)

# Map ownership onto ctx.cells (skipping any cell already pinned to a BEL)
ctx_owner = {}
ctx_fabric = {}  # cn -> (cname_obj, cell, ct)
for cname_obj, cell in ctx.cells:
    ct = str(cell.type)
    if ct not in FABRIC_TYPES:
        continue
    cn = str(cname_obj)
    has_bel = False
    try:
        if getattr(cell, "bel", None):
            has_bel = True
    except Exception:
        pass
    try:
        if cell.attrs.get("BEL"):
            has_bel = True
    except Exception:
        pass
    if has_bel:
        continue
    ctx_fabric[cn] = (cname_obj, cell, ct)
    if "u_ddr3_ch0_wrap" in cn:
        ctx_owner[cn] = "ch0"
    elif "u_ddr3_ch1_wrap" in cn:
        ctx_owner[cn] = "ch1"
    elif "u_compute_zone" in cn:
        ctx_owner[cn] = "compute"
    elif cn in json_owner:
        ctx_owner[cn] = json_owner[cn]

# 3 passes of neighbor propagation over ctx.nets (catches packer-synthesized cells like dffopt LUTs)
ctx_prop_total = 0
try:
    cell_nbrs = defaultdict(list)
    for net_name_obj, net in ctx.nets:
        nn = str(net_name_obj)
        if any(tok in nn for tok in SKIP_TOKENS):
            continue
        drv_cell = None
        drv_port = ""
        try:
            drv = net.driver
            if drv is not None and drv.cell is not None:
                drv_cell = str(drv.cell.name)
                drv_port = str(drv.port)
        except Exception:
            drv_cell = None
        if drv_port in CLK_PORTS:
            drv_cell = None
        user_cells = []
        for u in net.users:
            try:
                if u.cell is None:
                    continue
                if str(u.port) in CLK_PORTS:
                    continue
                user_cells.append(str(u.cell.name))
            except Exception:
                continue
        if drv_cell is not None:
            for uc in user_cells:
                if uc in ctx_fabric and drv_cell != uc:
                    cell_nbrs[uc].append(drv_cell)
                if drv_cell in ctx_fabric and drv_cell != uc:
                    cell_nbrs[drv_cell].append(uc)

    for _ in range(3):
        changed = 0
        for cn, (_, _, ct) in ctx_fabric.items():
            if cn in ctx_owner or ct not in ("SLICE_LUTX", "CARRY4", "SELMUX2_1"):
                continue
            nbr = Counter()
            for nb in cell_nbrs.get(cn, ()):
                if nb in ctx_owner:
                    nbr[ctx_owner[nb]] += 1
            if len(nbr) == 1:
                ctx_owner[cn] = next(iter(nbr))
                changed += 1
            elif nbr:
                top_o, top_c = nbr.most_common(1)[0]
                tot = sum(nbr.values())
                if top_o in PRIORITY_REGIONS and top_c * 2 >= tot:
                    ctx_owner[cn] = top_o
                    changed += 1
        ctx_prop_total += changed
        if not changed:
            break
    print(f"PRE_PLACE_CTX_PROPAGATED={ctx_prop_total}", flush=True)
except Exception as e:
    print(f"PRE_PLACE_CTX_PROP_SKIPPED ({e})", flush=True)

# Cluster consistency via constr_parent
cell_name_to_obj = {cn: cell for cn, (_, cell, _) in ctx_fabric.items()}

def cluster_root_name(cn):
    seen = set()
    cur = cn
    while cur not in seen:
        seen.add(cur)
        cobj = cell_name_to_obj.get(cur)
        if cobj is None:
            return cur
        try:
            parent = getattr(cobj, "constr_parent", None)
        except Exception:
            return cur
        if parent is None:
            return cur
        pn = str(parent.name) if hasattr(parent, "name") else str(parent)
        if not pn or pn == "None" or pn == cur:
            return cur
        cur = pn
    return cur

clusters = defaultdict(list)
for cn in ctx_fabric:
    clusters[cluster_root_name(cn)].append(cn)

final_owner = {}
mixed_clusters = 0
for root, members in clusters.items():
    regs = {ctx_owner[m] for m in members if m in ctx_owner}
    if len(regs) == 1:
        r = next(iter(regs))
        for m in members:
            final_owner[m] = r
    elif len(regs) > 1:
        mixed_clusters += 1

print(f"PRE_PLACE_MIXED_CLUSTERS={mixed_clusters}", flush=True)

# Pack-safe cross-region conflict guard over ctx.nets (handles 45a986b where constr_parent is None)
CHAIN_TYPES = {"CARRY4", "SELMUX2_1"}
PACK_DRV_TYPES = {"SLICE_LUTX", "CARRY4", "SELMUX2_1"}
PACK_USR_TYPES = {"SLICE_FFX", "CARRY4", "SELMUX2_1"}

uf_parent = {}
uf_nodes = set()
def uf_find(x):
    while uf_parent.get(x, x) != x:
        uf_parent[x] = uf_parent.get(uf_parent[x], uf_parent[x])
        x = uf_parent[x]
    return x

def uf_union(a, b):
    uf_nodes.add(a)
    uf_nodes.add(b)
    ra, rb = uf_find(a), uf_find(b)
    if ra != rb:
        uf_parent[ra] = rb

lut_pack_edges = []  # (drv_cn, [ff_d_usr_cn, ...])
for net_name_obj, net in ctx.nets:
    nn = str(net_name_obj)
    if any(tok in nn for tok in SKIP_TOKENS):
        continue
    drv_cell = None
    drv_port = ""
    try:
        drv = net.driver
        if drv is not None and drv.cell is not None:
            drv_cell = str(drv.cell.name)
            drv_port = str(drv.port)
    except Exception:
        continue
    if drv_cell is None or drv_cell not in ctx_fabric or drv_port in CLK_PORTS:
        continue
    drv_ct = ctx_fabric[drv_cell][2]
    if drv_ct not in PACK_DRV_TYPES:
        continue
    pack_users = []
    for u in net.users:
        try:
            if u.cell is None:
                continue
            uport = str(u.port)
            if uport in CLK_PORTS:
                continue
            uc = str(u.cell.name)
            if uc not in ctx_fabric:
                continue
            uct = ctx_fabric[uc][2]
            if uct in CHAIN_TYPES or (uct == "SLICE_FFX" and uport.startswith("D")):
                pack_users.append(uc)
        except Exception:
            continue
    if not pack_users:
        continue
    if drv_ct in CHAIN_TYPES:
        for uc in pack_users:
            uf_union(drv_cell, uc)
    elif drv_ct == "SLICE_LUTX":
        ff_d_users = []
        for uc in pack_users:
            if ctx_fabric[uc][2] in CHAIN_TYPES:
                uf_union(drv_cell, uc)
            else:
                ff_d_users.append(uc)
        if ff_d_users:
            lut_pack_edges.append((drv_cell, ff_d_users))

chain_groups = defaultdict(list)
for cn in ctx_fabric:
    if cn in uf_nodes:
        chain_groups[uf_find(cn)].append(cn)

dropped = set()
chain_dropped = 0
for members in chain_groups.values():
    regs = {final_owner[m] for m in members if m in final_owner}
    if len(regs) > 1:
        for m in members:
            if m in final_owner:
                dropped.add(m)
                del final_owner[m]
                chain_dropped += 1

lut_dropped = 0
for drv_cn, ff_d_users in lut_pack_edges:
    group = [drv_cn] + ff_d_users
    regs = {final_owner[m] for m in group if m in final_owner}
    if len(regs) > 1:
        for m in group:
            if m in final_owner:
                dropped.add(m)
                del final_owner[m]
                lut_dropped += 1

print(
    f"PRE_PLACE_PACK_CONFLICTS_DROPPED={len(dropped)} (chain={chain_dropped}, lut_pack={lut_dropped})",
    flush=True,
)
assert len(dropped) < 250, f"Too many pack-conflict drops: {len(dropped)}"

reg_cells = defaultdict(list)
reg_luts = Counter()
reg_ffs = Counter()
for cn, r in final_owner.items():
    cname_obj, _, ct = ctx_fabric[cn]
    reg_cells[r].append(cname_obj)
    if ct == "SLICE_LUTX":
        reg_luts[r] += 1
    elif ct == "SLICE_FFX":
        reg_ffs[r] += 1

def count_bels(x0, y0, x1, y1):
    lb = 0
    fb = 0
    for x, y, is_lut, is_ff, _ in slice_bels:
        if x0 <= x <= x1 and y0 <= y <= y1:
            if is_lut:
                lb += 1
            elif is_ff:
                fb += 1
    return lb, fb

api_form_reported = {}

def call_region_api(fn, args_str, args_id, label):
    try:
        res = fn(*args_str)
        if label not in api_form_reported:
            api_form_reported[label] = "str"
            print(f"PRE_PLACE_API_FORM {label}: str", flush=True)
        return res
    except TypeError:
        res = fn(*args_id)
        if label not in api_form_reported:
            api_form_reported[label] = "id"
            print(f"PRE_PLACE_API_FORM {label}: id", flush=True)
        return res

def apply_region(rname, reg_key, x0, y0, x1, y1, min_factor):
    cobjs = reg_cells.get(reg_key, [])
    lc = reg_luts[reg_key]
    fc = reg_ffs[reg_key]
    lb, fb = count_bels(x0, y0, x1, y1)
    assert lb >= min_factor * lc, f"{rname}: insufficient LUT BELs {lb} < {min_factor}*{lc} (x={x0}..{x1}, y={y0}..{y1})"
    assert fb >= min_factor * fc, f"{rname}: insufficient FF BELs {fb} < {min_factor}*{fc} (x={x0}..{x1}, y={y0}..{y1})"
    ctx.createRectangularRegion(rname, 0, 0, -1, -1)
    for x, y, _, _, bel in slice_bels:
        if x0 <= x <= x1 and y0 <= y <= y1:
            call_region_api(ctx.addBelToRegion, (rname, bel), (rname, str(bel)), "addBelToRegion")
    for cname_obj in cobjs:
        call_region_api(ctx.constrainCellToRegion, (str(cname_obj), rname), (cname_obj, rname), "constrainCellToRegion")
    lut_util = (lc / lb) if lb else 0.0
    ff_util = (fc / fb) if fb else 0.0
    print(
        f"PRE_PLACE_REGION {rname}: x={x0}..{x1} y={y0}..{y1} "
        f"lut={lc}/{lb} ({lut_util*100:.1f}%) ff={fc}/{fb} ({ff_util*100:.1f}%) "
        f"constrained={len(cobjs)}",
        flush=True,
    )

def pick_x1(reg_key, y0, y1, x1_start=48, x1_max=92, min_factor=2.5):
    lc = reg_luts[reg_key]
    fc = reg_ffs[reg_key]
    x1 = x1_start
    while x1 <= x1_max:
        lb, fb = count_bels(0, y0, x1, y1)
        if lb >= min_factor * lc and fb >= min_factor * fc:
            return x1
        x1 += 4
    raise AssertionError(f"{reg_key}: exceeded x1={x1_max} for y={y0}..{y1} (lut={lc}, ff={fc})")

ch_min_factor = 2.20 if IS_HIMBAECHEL else 2.00
ch0_x1 = pick_x1("ch0", 20, 139, 55, 88, ch_min_factor)
ch1_x1 = pick_x1("ch1", 260, 379, 55, 88, ch_min_factor)

assert reg_ffs["smbus"] >= 140, f"smbus FF count too low: {reg_ffs['smbus']}"
assert reg_ffs["csr"] >= 750, f"csr FF count too low: {reg_ffs['csr']}"
assert reg_ffs["dma_sys"] >= 450, f"dma_sys FF count too low: {reg_ffs['dma_sys']}"
assert reg_ffs["dma_125m"] >= 1800, f"dma_125m FF count too low: {reg_ffs['dma_125m']}"
assert reg_ffs["pcie_user"] >= 450, f"pcie_user FF count too low: {reg_ffs['pcie_user']}"
assert reg_ffs["compute"] >= 95, f"compute FF count too low: {reg_ffs['compute']}"

apply_region("ch0_region",       "ch0",       0,   20,  ch0_x1, 139, ch_min_factor)
apply_region("ch1_region",       "ch1",       0,   260, ch1_x1, 379, ch_min_factor)
apply_region("smbus_region",     "smbus",     0,   190, 32,     239, 3.0)
apply_region("compute_region",   "compute",   33,  161, 48,     189, 3.0)
apply_region("csr_region",       "csr",       49,  161, 87,     239, 3.0)
apply_region("dma_sys_region",   "dma_sys",   88,  175, 113,    260, 2.4)
apply_region("dma_125m_region",  "dma_125m",  114, 165, 147,    275, 2.2)
# Strictly LEFT of PCIE_BOT (SLICE_X148..169, Y=186..243 = 1276 SLICEs = 24.7% FF, zero cap risk, 58 rows tall)
apply_region("pcie_user_region", "pcie_user", 148, 186, 169,    243, 2.5)
apply_region("pipe_region",      "pipe",      170, 200, 189,    290, 3.0)

# Split all 52 non-MIM BRAMs cleanly by owning subsystem:
#  - ch0_bram_region: 8 g_rdf_slice RAMB36E1 inside ch0 compact columns (bx in 0,1, grid_x=19,48, sy=0..159)
#  - ch1_bram_region: 8 g_rdf_slice RAMB36E1 inside ch1 compact columns (bx in 0,1, grid_x=19,48, sy=240..399)
#  - dma_cdc_bram_region: 16 async FIFO RAMB36E1 on bx in (7,8), sy=175..269
#  - dma_125m_bram_region: 4 lb_mem RAMB36E1 + 8 rb_bank RAMB18E1 on bx==9 (grid_x=244, inside dma_125m_region), sy=175..269
#  - bridge_uclk_bram_region: 4 rx_bridge + 4 tx_bridge RAMB36E1 on bx in (9,10), sy=185..244 (excl. pinned MIM sites)
ch0_bram_cells = [c for c in dma_bram_cells if "u_ddr3_ch0_wrap" in str(c)]
ch1_bram_cells = [c for c in dma_bram_cells if "u_ddr3_ch1_wrap" in str(c)]
dma_cdc_bram_cells = [c for c in dma_bram_cells if "u_h2c_fifo" in str(c) or "u_c2h_fifo" in str(c) or "g_desc_bram" in str(c)]
dma_125m_bram_cells = [c for c in dma_bram_cells if "g_lb_bram" in str(c) or "g_rb_bank" in str(c)]
bridge_uclk_bram_cells = [c for c in dma_bram_cells if "g_rx_slice" in str(c) or "g_tx_slice" in str(c)]
assert len(ch0_bram_cells) == 8, f"Expected 8 CH0 rdf BRAMs, got {len(ch0_bram_cells)}"
assert len(ch1_bram_cells) == 8, f"Expected 8 CH1 rdf BRAMs, got {len(ch1_bram_cells)}"
assert len(dma_cdc_bram_cells) == 18, f"Expected 18 CDC+DMAQ BRAMs, got {len(dma_cdc_bram_cells)}"
assert len(dma_125m_bram_cells) == 12, f"Expected 12 125MHz DMA BRAMs (4 lb + 8 rb), got {len(dma_125m_bram_cells)}"
assert len(bridge_uclk_bram_cells) == 8, f"Expected 8 250MHz bridge BRAMs (4 rx + 4 tx), got {len(bridge_uclk_bram_cells)}"

for rname, c_list, sy_min, sy_max in (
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
    print(f"PRE_PLACE_REGION {rname}: bx in (0,1,2) sy={sy_min}..{sy_max} ramb36_sites={n_b36} constrained={len(c_list)}", flush=True)

ctx.createRectangularRegion("dma_cdc_bram_region", 0, 0, -1, -1)
n_cdc_b36 = 0
for bx, by, sy_lo, sy_hi, bel in ramb36_bels:
    if bx in (7, 8) and sy_lo >= 175 and sy_hi <= 269:
        call_region_api(ctx.addBelToRegion, ("dma_cdc_bram_region", bel), ("dma_cdc_bram_region", str(bel)), "addBelToRegion")
        if str(ctx.getBelType(bel)) in ("RAMB36E1_RAMB36E1", "RAMB36E1"):
            n_cdc_b36 += 1
assert n_cdc_b36 >= 24, f"Insufficient CDC DMA BRAM sites: ramb36={n_cdc_b36}"
for cname_obj in dma_cdc_bram_cells:
    call_region_api(ctx.constrainCellToRegion, (str(cname_obj), "dma_cdc_bram_region"), (cname_obj, "dma_cdc_bram_region"), "constrainCellToRegion")
print(
    f"PRE_PLACE_REGION dma_cdc_bram_region: bx in (7,8) sy=175..269 ramb36_sites={n_cdc_b36} constrained={len(dma_cdc_bram_cells)}",
    flush=True,
)

ctx.createRectangularRegion("dma_125m_bram_region", 0, 0, -1, -1)
n_125_b36 = 0
n_125_b18 = 0
for bx, by, sy_lo, sy_hi, bel in ramb36_bels:
    if bx == 9 and sy_lo >= 175 and sy_hi <= 269:
        call_region_api(ctx.addBelToRegion, ("dma_125m_bram_region", bel), ("dma_125m_bram_region", str(bel)), "addBelToRegion")
        if str(ctx.getBelType(bel)) in ("RAMB36E1_RAMB36E1", "RAMB36E1"):
            n_125_b36 += 1
for bx, by18, sy_lo, sy_hi, bel in ramb18_bels:
    if bx == 9 and sy_lo >= 175 and sy_hi <= 269:
        call_region_api(ctx.addBelToRegion, ("dma_125m_bram_region", bel), ("dma_125m_bram_region", str(bel)), "addBelToRegion")
        if str(ctx.getBelType(bel)) in ("RAMB18E1_RAMB18E1", "RAMB18E1"):
            n_125_b18 += 1
assert n_125_b36 >= 14 and n_125_b18 >= 28, f"Insufficient 125MHz DMA BRAM sites: ramb36={n_125_b36}, ramb18={n_125_b18}"
for cname_obj in dma_125m_bram_cells:
    call_region_api(ctx.constrainCellToRegion, (str(cname_obj), "dma_125m_bram_region"), (cname_obj, "dma_125m_bram_region"), "constrainCellToRegion")
print(
    f"PRE_PLACE_REGION dma_125m_bram_region: bx=9 sy=175..269 ramb36_sites={n_125_b36} ramb18_sites={n_125_b18} constrained={len(dma_125m_bram_cells)}",
    flush=True,
)

ctx.createRectangularRegion("bridge_uclk_bram_region", 0, 0, -1, -1)
n_brg_b36 = 0
for bx, by, sy_lo, sy_hi, bel in ramb36_bels:
    if bx in (9, 10) and sy_lo >= 185 and sy_hi <= 244 and (bx, by) not in PINNED_RAMB36_XY:
        call_region_api(ctx.addBelToRegion, ("bridge_uclk_bram_region", bel), ("bridge_uclk_bram_region", str(bel)), "addBelToRegion")
        if str(ctx.getBelType(bel)) in ("RAMB36E1_RAMB36E1", "RAMB36E1"):
            n_brg_b36 += 1
assert n_brg_b36 >= 14, f"Insufficient bridge uclk BRAM sites: ramb36={n_brg_b36}"
for cname_obj in bridge_uclk_bram_cells:
    call_region_api(ctx.constrainCellToRegion, (str(cname_obj), "bridge_uclk_bram_region"), (cname_obj, "bridge_uclk_bram_region"), "constrainCellToRegion")
print(
    f"PRE_PLACE_REGION bridge_uclk_bram_region: bx in (9,10) sy=185..244 ramb36_sites={n_brg_b36} constrained={len(bridge_uclk_bram_cells)}",
    flush=True,
)
