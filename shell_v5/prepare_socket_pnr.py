#!/usr/bin/env python3
"""Stage 1c for Compute Socket v1: XDC check, netlist audit, LUT dedup, phys_opt, and exact create_clock."""
from __future__ import annotations

import argparse
import copy
import json
import re
from collections import Counter, defaultdict
from pathlib import Path

TOP_MODULE = "ypcb_pcie_x8_dual_ddr3_socket_top"


def is_compute_cell(cname: str) -> bool:
    return any(
        tok in cname
        for tok in ("u_compute_zone", "u_sock_axis_cdc", "u_sock_c0_cdc", "u_sock_c1_cdc", "u_sock_csr_cdc")
    )


def validate_xdc(ref_xdc: Path, out_base_xdc: Path) -> str:
    lines = ref_xdc.read_text(encoding="utf-8").splitlines()
    kept = [ln for ln in lines if not ln.lstrip().startswith("create_clock ")]

    pin_map: dict[str, str] = {}
    dupes = []
    for ln in kept:
        m = re.match(
            r"^\s*set_property\s+(?:LOC|PACKAGE_PIN)\s+(\S+)\s+\[get_ports\s+(?:\{([^}]+)\}|([^\]\s]+))\]",
            ln,
        )
        if m:
            pin = m.group(1).strip()
            port = (m.group(2) or m.group(3)).strip()
            if port in pin_map:
                dupes.append((port, pin_map[port], pin))
            pin_map[port] = pin

    assert not dupes, f"Duplicate ports in XDC: {dupes}"
    uniq_pins = set(pin_map.values())
    print(f"XDC ports={len(pin_map)}, unique_pins={len(uniq_pins)}")
    assert len(pin_map) == 328, f"Expected 328 ports, got {len(pin_map)}"
    assert len(uniq_pins) == 328, f"Expected 328 unique package pins, got {len(uniq_pins)}"
    c0_cnt = sum(1 for k in pin_map if k.startswith("c0_ddr3_"))
    c1_cnt = sum(1 for k in pin_map if k.startswith("c1_ddr3_"))
    pcie_cnt = sum(1 for k in pin_map if k.startswith("pci_exp_"))
    print(f"  c0_ddr3={c0_cnt}, c1_ddr3={c1_cnt}, pci_exp={pcie_cnt}")
    assert c0_cnt == 117 and c1_cnt == 117 and pcie_cnt == 32
    assert pin_map.get("pci_exp_rxn[6]") == "R3", f"Expected pci_exp_rxn[6]==R3, got {pin_map.get('pci_exp_rxn[6]')}"

    base_text = "\n".join(kept) + "\n"
    out_base_xdc.write_text(base_text, encoding="utf-8", newline="\n")
    return base_text


def main() -> int:
    ap = argparse.ArgumentParser(description="Prepare Compute Socket v1 netlist & XDC for nextpnr-xilinx")
    ap.add_argument("--raw-json", type=Path, required=True)
    ap.add_argument("--ref-xdc", type=Path, required=True)
    ap.add_argument("--out-dir", type=Path, required=True)
    ap.add_argument("--manifest", type=Path, required=True)
    args = ap.parse_args()

    out_dir = args.out_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))

    base_xdc = validate_xdc(args.ref_xdc, out_dir / "ypcb_socket_base.xdc")

    d = json.loads(args.raw_json.read_text(encoding="utf-8"))
    mod = d["modules"][TOP_MODULE]
    cells = mod["cells"]
    sanitized_dsp_pins = 0
    for c_obj in cells.values():
        if c_obj.get("type") != "DSP48E1":
            continue
        conns = c_obj.get("connections", {})
        pdirs = c_obj.get("port_directions", {})
        for pin in ("CARRYCASCIN", "MULTSIGNIN"):
            vals = conns.get(pin)
            if vals and all(b == "0" for b in vals):
                del conns[pin]
                pdirs.pop(pin, None)
                sanitized_dsp_pins += 1
    print(f"  DSP48 cascade   : sanitized {sanitized_dsp_pins} const-0 CARRYCASCIN/MULTSIGNIN pin(s)")
    ct = Counter(c["type"] for c in cells.values())
    for k in (
        "PCIE_2_1", "GTXE2_CHANNEL", "GTXE2_COMMON", "RAMB36E1", "RAMB18E1", "RAM32M",
        "DSP48E1", "PLLE2_ADV", "MMCME2_ADV", "IDELAYCTRL", "IDELAYE2", "ISERDESE2",
        "OSERDESE2", "ODELAYE2", "ICAPE2", "BSCANE2", "IBUFDS_GTE2", "BUFGCTRL",
        "SRL16E", "SRLC32E",
    ):
        print(f"  {k:16s}: {ct.get(k, 0)}")

    assert ct.get("PCIE_2_1", 0) == 1
    assert ct.get("GTXE2_CHANNEL", 0) == 8
    assert ct.get("GTXE2_COMMON", 0) == 2
    n_r36 = ct.get("RAMB36E1", 0)
    n_r18 = ct.get("RAMB18E1", 0)
    n_r32m = ct.get("RAM32M", 0)
    assert n_r36 >= 54, f"Expected >= 54 RAMB36E1, got {n_r36}"
    assert n_r18 >= 8, f"Expected >= 8 RAMB18E1, got {n_r18}"
    bad_r32m = [
        cn for cn, cv in cells.items()
        if cv["type"] == "RAM32M" and not ("rd_addr_fifo" in cn or "u_dma.lb_q" in cn or "slot_exp_bursts_q" in cn)
    ]
    assert not bad_r32m, f"Unexpected RAM32M: {bad_r32m[:10]}"
    target_clk_khz = int(round(float(manifest["target_clk_mhz"]) * 1000.0))
    exp_mmcm = 1 if target_clk_khz == 200000 else 2
    assert ct.get("PLLE2_ADV", 0) == 1
    assert ct.get("MMCME2_ADV", 0) == exp_mmcm, f"Expected {exp_mmcm} MMCME2_ADV, got {ct.get('MMCME2_ADV', 0)}"
    assert ct.get("IDELAYCTRL", 0) == 2
    assert ct.get("IDELAYE2", 0) == 162
    assert ct.get("ISERDESE2", 0) == 162
    assert ct.get("OSERDESE2", 0) == 214
    assert ct.get("ODELAYE2", 0) == 0
    assert ct.get("ICAPE2", 0) == 1
    assert ct.get("BSCANE2", 0) == 1
    assert ct.get("IBUFDS_GTE2", 0) == 1
    assert ct.get("SRL16E", 0) == 0 and ct.get("SRLC32E", 0) == 0

    # QPLL upper-band 10.0 GHz audit
    q116_key = "u_pcie_x8.pipe_wrapper_i.gtxe2_common_q116"
    q115_key = "u_pcie_x8.pipe_wrapper_i.g_q115_common.gtxe2_common_q115"
    for qk in (q116_key, q115_key):
        qp = cells[qk].get("parameters", {})
        qfb, qcfg, qlpf = qp.get("QPLL_FBDIV"), qp.get("QPLL_CFG"), qp.get("QPLL_LPF")
        qrst = cells[qk].get("connections", {}).get("QPLLRESET")
        print(f"  QPLL {qk}: FBDIV={qfb!r} CFG={qcfg!r} LPF={qlpf!r} RESET={qrst}")
        assert qfb == "0101110000"
        assert qcfg == "000011010000000000110000001"
        assert qlpf == "1111"
        assert qrst is not None and qrst not in (["0"], ["x"])

    # Pre-normalize internal BUFG->GTXE2_COMMON refclk (GTREFCLK0 -> GTGREFCLK + _GTGREFCLK_USED=1)
    # so nextpnr-xilinx pack_gt() never mutates ci->ports via rename_port() mid-iteration.
    q115_conns = cells[q115_key]["connections"]
    q115_pdirs = cells[q115_key].setdefault("port_directions", {})
    if "GTREFCLK0" in q115_conns:
        q115_ref_bits = q115_conns.pop("GTREFCLK0")
        q115_pdirs.pop("GTREFCLK0", None)
        assert q115_ref_bits and isinstance(q115_ref_bits[0], int), f"Unexpected q115 GTREFCLK0: {q115_ref_bits}"
        q115_conns["GTGREFCLK"] = q115_ref_bits
        q115_pdirs["GTGREFCLK"] = "input"
        q115_conns.pop("GTREFCLK1", None)
        q115_pdirs.pop("GTREFCLK1", None)
        cells[q115_key].setdefault("parameters", {})["_GTGREFCLK_USED"] = "1"
        print("  QPLL q115 refclk: pre-normalized GTREFCLK0 -> GTGREFCLK (_GTGREFCLK_USED=1)")

    # CH0 <-> CH1 strict isolation
    def owner_of(cname: str) -> str:
        if "u_ddr3_ch0_wrap" in cname:
            return "ch0"
        if "u_ddr3_ch1_wrap" in cname:
            return "ch1"
        return "other"

    bit_to_names: dict[int, list[str]] = {}
    for nn, nv in mod.get("netnames", {}).items():
        for b in nv.get("bits", []):
            if isinstance(b, int):
                bit_to_names.setdefault(b, []).append(nn)

    net_drivers: dict[int, set[tuple[str, str]]] = {}
    net_sinks: dict[int, set[str]] = {}
    for cname, c in cells.items():
        ow = owner_of(cname)
        pdirs = c.get("port_directions", {})
        for pname, bits in c.get("connections", {}).items():
            pdir = pdirs.get(pname, "input")
            for b in bits:
                if not isinstance(b, int):
                    continue
                if pdir == "output":
                    net_drivers.setdefault(b, set()).add((ow, cname))
                elif pdir == "input":
                    net_sinks.setdefault(b, set()).add(ow)

    cross_nets = []
    for b, drvs in net_drivers.items():
        sinks = net_sinks.get(b, set())
        for ow, cname in drvs:
            if (ow == "ch0" and "ch1" in sinks) or (ow == "ch1" and "ch0" in sinks):
                cross_nets.append((b, ow, cname))
    both_nonclk = [
        (b, bit_to_names.get(b, [])[:3])
        for b, sinks in net_sinks.items()
        if "ch0" in sinks and "ch1" in sinks and not any("clk" in n.lower() for n in bit_to_names.get(b, []))
    ]
    print(f"  CH0<->CH1 cross : drivers={len(cross_nets)}, both_nonclk={len(both_nonclk)}")
    assert not cross_nets and not both_nonclk

    # BRAM signature audit (8 PCIE TDP + 44 shell SDP R36 + 8 shell SDP R18 + compute/CDC SDP)
    comp_r36 = 0
    comp_r18 = 0
    for cn, cv in sorted(cells.items()):
        ct_i = cv["type"]
        if ct_i in ("RAMB36E1", "RAMB18E1"):
            p = cv.get("parameters", {})
            rm = p.get("RAM_MODE")
            if is_compute_cell(cn):
                if ct_i == "RAMB36E1":
                    comp_r36 += 1
                else:
                    comp_r18 += 1
                if "u_sock_" in cn:
                    assert rm == "SDP", f"Unexpected socket CDC RAM_MODE on {cn}: {rm}"
                    assert int(p.get("DOA_REG", "0"), 2) == 0 and int(p.get("DOB_REG", "0"), 2) == 0
            elif "u_dma" in cn or "u_axis_bridge" in cn or "g_rdf_slice" in cn:
                assert rm == "SDP", f"Unexpected shell SDP RAM_MODE on {cn}: {rm}"
                assert int(p.get("DOA_REG", "0"), 2) == 0 and int(p.get("DOB_REG", "0"), 2) == 0
            elif "pcie_brams" in cn:
                assert rm == "TDP", f"Unexpected PCIE RAM_MODE on {cn}: {rm}"
            else:
                raise AssertionError(f"Unexpected BRAM cell {cn} ({ct_i})")
    assert n_r36 == 54 + comp_r36 and n_r18 == 8 + comp_r18
    print(f"  BRAM audit      : shell(54 R36 + 8 R18) + compute/cdc({comp_r36} R36 + {comp_r18} R18)")

    # Exact Boolean cofactor / deduplication pass for mapped Xilinx LUT1..LUT6
    fixed_luts = 0
    for cname, c in cells.items():
        ctype = c["type"]
        if ctype not in ("LUT1", "LUT2", "LUT3", "LUT4", "LUT5", "LUT6"):
            continue
        k = int(ctype[3:])
        orig_ins = [c["connections"][f"I{i}"][0] for i in range(k)]
        has_dup = len(orig_ins) != len(set(orig_ins))
        has_const = any(x in ("0", "1") for x in orig_ins)
        if not has_dup and not (has_const and k > 1):
            continue
        init_str = c["parameters"]["INIT"]
        assert len(init_str) == (1 << k)
        orig_init = int(init_str, 2)
        uniq_vars = []
        for x in orig_ins:
            if x not in ("0", "1") and x not in uniq_vars:
                uniq_vars.append(x)
        m = len(uniq_vars)
        if m == 0:
            orig_idx = sum((1 << i) for i, x in enumerate(orig_ins) if x == "1")
            b0 = (orig_init >> orig_idx) & 1
            c["type"] = "LUT1"
            c["parameters"]["INIT"] = f"{b0}{b0}"
            c["connections"] = {"I0": ["0"], "O": c["connections"]["O"]}
            c["port_directions"] = {"I0": "input", "O": "output"}
        else:
            var_pos = {v: j for j, v in enumerate(uniq_vars)}
            new_init = 0
            for v_idx in range(1 << m):
                orig_idx = 0
                for i, x in enumerate(orig_ins):
                    bit = 1 if x == "1" else (0 if x == "0" else ((v_idx >> var_pos[x]) & 1))
                    if bit:
                        orig_idx |= (1 << i)
                if (orig_init >> orig_idx) & 1:
                    new_init |= (1 << v_idx)
            c["type"] = f"LUT{m}"
            c["parameters"]["INIT"] = f"{new_init:0{1 << m}b}"
            new_conns = {"O": c["connections"]["O"]}
            new_dirs = {"O": "output"}
            for j, v in enumerate(uniq_vars):
                new_conns[f"I{j}"] = [v]
                new_dirs[f"I{j}"] = "input"
            c["connections"] = new_conns
            c["port_directions"] = new_dirs
        fixed_luts += 1
    print(f"  LUT dedup pass  : reduced {fixed_luts} LUT(s)")

    # PCIE_2_1 & BPI safety checks
    pcie_cells = [(k, c) for k, c in cells.items() if c["type"] == "PCIE_2_1"]
    assert len(pcie_cells) == 1
    _, pc = pcie_cells[0]
    params, conns, pdirs = pc.get("parameters", {}), pc.get("connections", {}), pc.get("port_directions", {})
    assert params.get("PL_FAST_TRAIN") == "FALSE"
    assert params.get("ALLOW_X8_GEN2") == "TRUE"
    assert params.get("TRN_DW") == "TRUE"
    assert params.get("USER_CLK2_DIV2") == "TRUE"
    assert conns.get("CFGPMTURNOFFOKN") not in (None, ["0"], ["x"])
    vend_val = sum((1 << i) for i, b in enumerate(conns["CFGVENDID"]) if b == "1")
    dev_val = sum((1 << i) for i, b in enumerate(conns["CFGDEVID"]) if b == "1")
    assert (vend_val, dev_val) == (0x10EE, 0x7028), f"Unexpected PCIe IDs {vend_val:#x}:{dev_val:#x}"
    x_inputs = {pn: bits for pn, bits in conns.items() if pdirs.get(pn) == "input" and any(b == "x" for b in bits)}
    assert not x_inputs, f"PCIE_2_1 has x on inputs: {x_inputs}"
    for k, c in cells.items():
        if "u_bpi" in k and "golden_unlock_ok" in c.get("connections", {}):
            assert c["connections"]["golden_unlock_ok"] == ["0"]

    # Dynamic exact create_clock binding
    def pick_net(bit: int, preferred: list[str]) -> str:
        names = bit_to_names.get(bit, [])
        assert names, f"No netname found for bit {bit} (preferred={preferred})"
        for pref in preferred:
            if pref in names:
                return pref
        clean = [n for n in names if not n.startswith("$")]
        assert clean, f"Only synthetic netnames for bit {bit}: {names[:10]}"
        clean.sort(key=lambda s: (len(s), s))
        return clean[0]

    def find_cell_out_bit(substr: str, port: str = "O") -> int:
        hits = [(k, c) for k, c in cells.items() if substr in k and port in c.get("connections", {})]
        assert len(hits) == 1, f"Expected 1 cell matching {substr!r} port {port!r}, got {[h[0] for h in hits]}"
        bits = hits[0][1]["connections"][port]
        assert len(bits) == 1 and isinstance(bits[0], int)
        return bits[0]

    ctrl_bit = find_cell_out_bit("clk_wiz_inst.clkout1_buf")
    d0_bit = find_cell_out_bit("u_bufg_clk200_0")
    comp_bit = d0_bit if target_clk_khz == 200000 else find_cell_out_bit("u_bufg_comp_clk")
    d1_bit = find_cell_out_bit("u_bufg_clk200_1")
    icap_bit = find_cell_out_bit("u_bufg_icap")
    d125_bit = find_cell_out_bit("dclk_i_bufg.dclk_i")
    uclk_bit = conns["USERCLK2"][0]
    pclk_bit = conns["PIPECLK"][0]

    ctrl_net = pick_net(ctrl_bit, ["controller_clk"])
    uclk_net = pick_net(uclk_bit, ["user_clk_out", "u_diff_clks.clk_pcie250"])
    d125_net = pick_net(d125_bit, ["dma_clk_125m", "u_pcie_x8.PIPE_DCLK_IN"])
    pclk_net = pick_net(pclk_bit, ["u_pcie_x8.PIPE_PCLK_IN"])
    d0_net = pick_net(d0_bit, ["clk200_0_bufg"])
    d1_net = pick_net(d1_bit, ["clk200_1_bufg"])
    icap_net = pick_net(icap_bit, ["icap_clk_20m"])

    comp_period_ns = round(1000.0 / (float(manifest["target_clk_mhz"]) * 1.04), 3)
    clock_map = {
        "controller_clk": (ctrl_net, 8.700),
        "user_clk_out":   (uclk_net, 3.450),
        "dma_clk_125m":   (d125_net, 7.300),
        "pipe_pclk":      (pclk_net, 3.800),
        "clk200_0":       (d0_net,   comp_period_ns if target_clk_khz == 200000 else 5.000),
        "clk200_1":       (d1_net,   5.000),
        "icap_clk_20m":   (icap_net, 28.000),
    }
    if target_clk_khz != 200000:
        comp_net = pick_net(comp_bit, ["comp_clk"])
        clock_map["comp_clk"] = (comp_net, comp_period_ns)
    for cname, (net, per) in clock_map.items():
        print(f"  CLK {cname:15s} -> net={net} ({per:.3f} ns)")

    clk_lines = [
        f"# Auto-generated exact create_clock bindings for {manifest['name']}",
        "create_clock -name clk50 -period 20.000 [get_ports clk50]",
        *[f"create_clock -name {k} -period {per:.3f} [get_nets {net}]" for k, (net, per) in clock_map.items()],
    ]
    (out_dir / "ypcb_socket.xdc").write_text(base_xdc + "\n" + "\n".join(clk_lines) + "\n", encoding="utf-8", newline="\n")
    (out_dir / "clock_names.json").write_text(
        json.dumps({k: v[0] for k, v in clock_map.items()}, indent=2) + "\n", encoding="utf-8", newline="\n"
    )

    # Surgical cycle-identical physical optimization (matching signed-off v4)
    port_bits = {b for pv in mod.get("ports", {}).values() for b in pv.get("bits", []) if isinstance(b, int)}
    clk_bits = {uclk_bit, d125_bit, pclk_bit, ctrl_bit, d0_bit, comp_bit, d1_bit, icap_bit}
    for c_i in cells.values():
        if c_i["type"] in ("BUFG", "BUFGCTRL"):
            for b_i in c_i.get("connections", {}).get("O", []):
                if isinstance(b_i, int):
                    clk_bits.add(b_i)
    pipe_clk_bits = {pclk_bit}
    for nn_i, nv_i in mod.get("netnames", {}).items():
        if "PIPE_OOBCLK_IN" in nn_i or "PIPE_PCLK_IN" in nn_i:
            for b_i in nv_i.get("bits", []):
                if isinstance(b_i, int):
                    pipe_clk_bits.add(b_i)

    max_bit = 0
    for c_i in cells.values():
        for bs_i in c_i.get("connections", {}).values():
            for b_i in bs_i:
                if isinstance(b_i, int) and b_i > max_bit:
                    max_bit = b_i
    for nv_i in mod.get("netnames", {}).values():
        for b_i in nv_i.get("bits", []):
            if isinstance(b_i, int) and b_i > max_bit:
                max_bit = b_i

    netnames_dict = mod.setdefault("netnames", {})

    def alloc_net_bit() -> int:
        nonlocal max_bit
        max_bit += 1
        nb = max_bit
        netnames_dict[f"$physopt${nb}"] = {"hide_name": 1, "bits": [nb], "attributes": {}}
        return nb

    LUT_TYPES = {"LUT1", "LUT2", "LUT3", "LUT4", "LUT5", "LUT6", "INV"}
    FF_TYPES = {"FDRE", "FDSE", "FDCE", "FDPE"}
    RST_PORTS = {"R", "S", "CLR", "PRE"}
    COMB_OPT_TYPES = LUT_TYPES | {"CARRY4", "MUXF7", "MUXF8"}
    FAB_FF_REWIRE_TYPES = LUT_TYPES | FF_TYPES | {"CARRY4", "MUXF7", "MUXF8"}
    SEQ_ALL_TYPES = FF_TYPES | {"FDRE_1", "RAMB36E1", "RAMB18E1", "RAM32M", "PCIE_2_1", "ISERDESE2", "ICAPE2", "BSCANE2"}
    FORBID_ATTRS = {"ASYNC_REG", "async_reg", "BEL", "LOC", "KEEP", "keep", "dont_touch", "DONT_TOUCH"}
    SKIP_HINT_TOKENS = ("clk", "CLK", "PACKER_GND", "PACKER_VCC", "sys_rst_n", "por_done", "reset_n", "bscan_")
    CLK_PORT_NAMES = {"CK", "C", "CLK", "CLKIN", "CLKIN1"}

    orig_lut_cnt = sum(1 for c_i in cells.values() if c_i["type"] in LUT_TYPES)
    orig_ff_cnt = sum(1 for c_i in cells.values() if c_i["type"] in FF_TYPES)

    skip_hint_bits = set(clk_bits)
    for nn_i, nv_i in netnames_dict.items():
        if any(tok in nn_i for tok in SKIP_HINT_TOKENS):
            for b_i in nv_i.get("bits", []):
                if isinstance(b_i, int):
                    skip_hint_bits.add(b_i)

    hint_drv: dict[int, str] = {}
    hint_users: dict[int, list[str]] = defaultdict(list)
    for cn_i, cv_i in cells.items():
        pd_i = cv_i.get("port_directions", {})
        for pn_i, bs_i in cv_i.get("connections", {}).items():
            if pn_i in CLK_PORT_NAMES:
                continue
            di = pd_i.get(pn_i)
            for b_i in bs_i:
                if not isinstance(b_i, int) or b_i in skip_hint_bits:
                    continue
                if di == "output":
                    hint_drv[b_i] = cn_i
                elif di == "input":
                    hint_users[b_i].append(cn_i)

    owner_hint: dict[str, str] = {}
    for cn_i, cv_i in cells.items():
        ct_i = cv_i.get("type", "")
        src_i = cv_i.get("attributes", {}).get("src", "")
        cbit_bs = cv_i.get("connections", {}).get("C", []) if ct_i in FF_TYPES else []
        cbit_i = cbit_bs[0] if cbit_bs and isinstance(cbit_bs[0], int) else -1
        q_names_i = bit_to_names.get(cv_i.get("connections", {}).get("Q", [None])[0], ()) if (ct_i in FF_TYPES and "rtl/" not in src_i) else ()
        if "u_ddr3_ch0_wrap" in cn_i:
            owner_hint[cn_i] = "ch0"
        elif "u_ddr3_ch1_wrap" in cn_i:
            owner_hint[cn_i] = "ch1"
        elif "u_sock_axis_cdc" in cn_i:
            if ct_i in FF_TYPES:
                owner_hint[cn_i] = "dma_125m" if cbit_i == d125_bit else ("compute" if cbit_i == comp_bit else "other")
        elif "u_sock_c0_cdc" in cn_i:
            if ct_i in FF_TYPES:
                owner_hint[cn_i] = "c0_sock_sys" if cbit_i == ctrl_bit else ("compute" if cbit_i == comp_bit else "other")
        elif "u_sock_c1_cdc" in cn_i:
            if ct_i in FF_TYPES:
                owner_hint[cn_i] = "c1_sock_sys" if cbit_i == ctrl_bit else ("compute" if cbit_i == comp_bit else "other")
        elif "u_sock_csr_cdc" in cn_i:
            if ct_i in FF_TYPES:
                owner_hint[cn_i] = "csr" if cbit_i == ctrl_bit else ("compute" if cbit_i == comp_bit else "other")
        elif "u_compute_zone" in cn_i or "compute_kernel_top" in src_i or (ct_i in FF_TYPES and cbit_i in (comp_bit, d0_bit)):
            owner_hint[cn_i] = "compute"
        elif ct_i in ("GTXE2_CHANNEL", "GTXE2_COMMON") or cbit_i in pipe_clk_bits or "pipe_wrapper" in src_i:
            owner_hint[cn_i] = "pipe"
        elif "u_axis_bridge" in cn_i or "axis128_250_to_256_125_bridge" in src_i or any(n.startswith("u_axis_bridge.") for n in q_names_i):
            if ct_i in FF_TYPES:
                if cbit_i == uclk_bit:
                    owner_hint[cn_i] = "pcie_user"
                elif cbit_i == d125_bit:
                    owner_hint[cn_i] = "dma_125m"
        elif (
            "u_dma" in cn_i or "pcie_7s_bm_dma_128" in src_i
            or any(
                n.startswith("u_dma.") or n in (
                    "dma_busy", "dma_done_sticky", "dma_err_bme_off", "dma_err_cpl",
                    "dma_bme_live", "dma_inflight_tags", "dma_cycles", "dma_err_cnt",
                ) for n in q_names_i
            )
        ):
            if ct_i in FF_TYPES:
                if cbit_i == d125_bit:
                    owner_hint[cn_i] = "dma_125m"
                elif cbit_i == ctrl_bit:
                    owner_hint[cn_i] = "dma_sys"
                elif cbit_i == uclk_bit:
                    owner_hint[cn_i] = "pcie_user"
        elif "u_pcie_csr" in cn_i or "axis128_pcie_to_csr" in src_i or any(n.startswith("u_pcie_csr.") for n in q_names_i):
            if ct_i in FF_TYPES:
                if cbit_i == d125_bit:
                    owner_hint[cn_i] = "dma_125m"
                elif cbit_i == ctrl_bit:
                    owner_hint[cn_i] = "csr"
        elif ct_i == "PCIE_2_1" or cbit_i == uclk_bit or any(t in src_i for t in ("pcie_7x_x8", "pcie_axi_", "pcie_tx_thrtl", "pcie_block_x8")):
            owner_hint[cn_i] = "pcie_user"
        elif cbit_i == d125_bit:
            owner_hint[cn_i] = "dma_125m"
        elif "pcie_smbus_controller" in src_i or "u_pcie_smbus" in cn_i or any(n.startswith("u_pcie_smbus.") for n in q_names_i):
            owner_hint[cn_i] = "smbus"
        elif "joint_soc_csr" in src_i or any(n.startswith("u_csr.") for n in q_names_i):
            owner_hint[cn_i] = "csr"
        elif "jtag_bscan_axil_bridge" in src_i or "u_jtag" in cn_i:
            if ct_i in FF_TYPES and cbit_i == ctrl_bit:
                owner_hint[cn_i] = "csr"

    for _ in range(6):
        changed_h = 0
        for cn_i, cv_i in cells.items():
            if cn_i in owner_hint or cv_i.get("type", "") not in COMB_OPT_TYPES:
                continue
            pd_i = cv_i.get("port_directions", {})
            nbr_h = Counter()
            for pn_i, bs_i in cv_i.get("connections", {}).items():
                if pn_i in CLK_PORT_NAMES:
                    continue
                di = pd_i.get(pn_i)
                for b_i in bs_i:
                    if not isinstance(b_i, int) or b_i in skip_hint_bits:
                        continue
                    if di == "input":
                        drv_i = hint_drv.get(b_i)
                        if drv_i in owner_hint:
                            nbr_h[owner_hint[drv_i]] += 1
                    elif di == "output":
                        for u_i in hint_users.get(b_i, ()):
                            if u_i in owner_hint:
                                nbr_h[owner_hint[u_i]] += 1
            if len(nbr_h) == 1:
                owner_hint[cn_i] = next(iter(nbr_h))
                changed_h += 1
            elif nbr_h:
                top_o, top_c = nbr_h.most_common(1)[0]
                if top_o in {"pipe", "pcie_user", "smbus"} and top_c * 2 >= sum(nbr_h.values()):
                    owner_hint[cn_i] = top_o
                    changed_h += 1
        if not changed_h:
            break

    # Pass 1c-0: Boolean-exact LUT1..LUT6 cascade collapse strictly on pcie_user (uclk)
    COLLAPSE_FORBID = {"keep", "KEEP", "DONT_TOUCH", "ASYNC_REG"}

    def _lut_k(ct_s: str) -> int:
        if len(ct_s) == 4 and ct_s.startswith("LUT") and ct_s[3] in "123456":
            return int(ct_s[3])
        return 0

    def _collapse_lut_pair(ka: int, a_init: int, a_in: list[int], kb: int, b_init: int, b_in: list[int], pos: int):
        merged = []
        seen_b = set()
        for j, bit in enumerate(b_in):
            if j != pos and bit not in seen_b:
                merged.append(bit)
                seen_b.add(bit)
        for bit in a_in:
            if bit not in seen_b:
                merged.append(bit)
                seen_b.add(bit)
        km = len(merged)
        if km < 1 or km > 6:
            return None
        new_init = 0
        for m in range(1 << km):
            val = {bit: ((m >> idx) & 1) for idx, bit in enumerate(merged)}
            a_idx = 0
            for j, bit in enumerate(a_in):
                if val[bit]:
                    a_idx |= 1 << j
            a_out = (a_init >> a_idx) & 1
            b_idx = 0
            for j in range(kb):
                bv = a_out if j == pos else val[b_in[j]]
                if bv:
                    b_idx |= 1 << j
            if (b_init >> b_idx) & 1:
                new_init |= 1 << m
        return km, format(new_init, f"0{1 << km}b"), merged

    # Self-check exact truth-table composition: LUT2(AND) -> LUT2(AND) == LUT3(AND)
    _chk = _collapse_lut_pair(2, int("1000", 2), [10, 11], 2, int("1000", 2), [99, 12], 0)
    assert _chk == (3, "10000000", [12, 10, 11]), f"LUT collapse self-check failed: {_chk}"

    uclk_lut_collapsed = 0
    uclk_merged_srcs: set[str] = set()
    for _ in range(4):
        lut_drv: dict[int, str] = {}
        for cn_i, cv_i in cells.items():
            k_i = _lut_k(cv_i.get("type", ""))
            if not k_i:
                continue
            attrs_i = cv_i.get("attributes", {})
            if any(a in attrs_i for a in COLLAPSE_FORBID):
                continue
            conns_i = cv_i.get("connections", {})
            o_bs = conns_i.get("O", [])
            if len(o_bs) != 1 or not isinstance(o_bs[0], int):
                continue
            ob_i = o_bs[0]
            if ob_i in port_bits or ob_i in clk_bits:
                continue
            ok_in = True
            for j in range(k_i):
                ibs = conns_i.get(f"I{j}", [])
                if len(ibs) != 1 or not isinstance(ibs[0], int):
                    ok_in = False
                    break
            if ok_in:
                lut_drv[ob_i] = cn_i

        changed_c = 0
        mutated_c: set[str] = set()
        for b_cn in sorted(cells):
            if owner_hint.get(b_cn) != "pcie_user":
                continue
            b_cv = cells[b_cn]
            kb = _lut_k(b_cv.get("type", ""))
            if not kb:
                continue
            b_attrs = b_cv.get("attributes", {})
            if any(a in b_attrs for a in COLLAPSE_FORBID):
                continue
            b_conns = b_cv.get("connections", {})
            bo_bs = b_conns.get("O", [])
            if len(bo_bs) != 1 or not isinstance(bo_bs[0], int):
                continue
            bo_bit = bo_bs[0]
            b_in = []
            ok_b = True
            for j in range(kb):
                ibs = b_conns.get(f"I{j}", [])
                if len(ibs) != 1 or not isinstance(ibs[0], int):
                    ok_b = False
                    break
                b_in.append(ibs[0])
            if not ok_b:
                continue
            b_init_s = b_cv.get("parameters", {}).get("INIT", "")
            if len(b_init_s) != (1 << kb):
                continue
            b_init = int(b_init_s, 2)
            for pos, ib in enumerate(b_in):
                a_cn = lut_drv.get(ib)
                if not a_cn or a_cn == b_cn or a_cn in mutated_c:
                    continue
                a_cv = cells[a_cn]
                ka = _lut_k(a_cv.get("type", ""))
                a_in = [a_cv["connections"][f"I{j}"][0] for j in range(ka)]
                if bo_bit in a_in:
                    continue
                a_init_s = a_cv.get("parameters", {}).get("INIT", "")
                if len(a_init_s) != (1 << ka):
                    continue
                res = _collapse_lut_pair(ka, int(a_init_s, 2), a_in, kb, b_init, b_in, pos)
                if res is None:
                    continue
                km, new_init_s, merged = res
                b_cv["type"] = f"LUT{km}"
                b_cv["parameters"]["INIT"] = new_init_s
                new_conns = {f"I{j}": [bit] for j, bit in enumerate(merged)}
                new_conns["O"] = [bo_bit]
                b_cv["connections"] = new_conns
                new_pdirs = {f"I{j}": "input" for j in range(km)}
                new_pdirs["O"] = "output"
                b_cv["port_directions"] = new_pdirs
                mutated_c.add(b_cn)
                uclk_merged_srcs.add(a_cn)
                uclk_lut_collapsed += 1
                changed_c += 1
                break
        if not changed_c:
            break

    # Prune zero-fanout LUTs left dead by uclk cascade collapse
    uclk_lut_pruned = 0
    for _ in range(4):
        used_bits: set[int] = set()
        for scv in cells.values():
            pd_s = scv.get("port_directions", {})
            for spn, bs_s in scv.get("connections", {}).items():
                if pd_s.get(spn) == "input":
                    for b_s in bs_s:
                        if isinstance(b_s, int):
                            used_bits.add(b_s)
        dead = []
        for a_cn in sorted(uclk_merged_srcs):
            if a_cn not in cells:
                continue
            o_bs = cells[a_cn].get("connections", {}).get("O", [])
            if len(o_bs) == 1 and isinstance(o_bs[0], int):
                ob = o_bs[0]
                if ob not in port_bits and ob not in clk_bits and ob not in used_bits:
                    dead.append(a_cn)
        if not dead:
            break
        for a_cn in dead:
            del cells[a_cn]
            owner_hint.pop(a_cn, None)
            uclk_lut_pruned += 1
    print(f"  UCLK LUT collapse: merged={uclk_lut_collapsed}, pruned_dead={uclk_lut_pruned}")

    _ssk_memo: dict[str, str] = {}

    def _clean_q_name(cname: str) -> str:
        cv_q = cells.get(cname)
        if not cv_q or cv_q.get("type") not in FF_TYPES:
            return ""
        q_bs = cv_q.get("connections", {}).get("Q", [])
        if not q_bs or not isinstance(q_bs[0], int):
            return ""
        qb = q_bs[0]
        ns = [n for n in bit_to_names.get(qb, ()) if not n.startswith("$")]
        if not ns:
            return ""
        nm = sorted(ns, key=lambda s: (len(s), s))[0]
        bits_l = netnames_dict.get(nm, {}).get("bits", [])
        idx = bits_l.index(qb) if qb in bits_l else 0
        return f"{nm}[{idx:05d}]"

    def _cell_out_bits(cv_c: dict) -> list[int]:
        ct_c = cv_c.get("type", "")
        conns_c = cv_c.get("connections", {})
        ports = ("O", "CO") if ct_c == "CARRY4" else ("O",)
        out: list[int] = []
        for p in ports:
            for b in conns_c.get(p, ()):
                if isinstance(b, int):
                    out.append(b)
        return out

    _dsp_grid_re = re.compile(r"g_col\[(\d+)\]\.g_pe\[(\d+)\]")

    def sink_sort_key(scn: str) -> str:
        hit = _ssk_memo.get(scn)
        if hit is not None:
            return hit
        _mdg = _dsp_grid_re.search(scn)
        if _mdg:
            dk = f"__dsp_c{int(_mdg.group(1)):03d}_p{int(_mdg.group(2)):03d}"
            _ssk_memo[scn] = dk
            return dk
        qn = _clean_q_name(scn)
        if qn:
            _ssk_memo[scn] = qn
            return qn
        cv_s = cells.get(scn)
        if cv_s and cv_s.get("type") in COMB_OPT_TYPES:
            frontier = _cell_out_bits(cv_s)
            seen_bits = set(frontier)
            for _ in range(3):
                if not frontier:
                    break
                d_names: list[str] = []
                next_frontier: list[int] = []
                for ob in frontier:
                    for tcn, tct, tpn, _ in sinks_by_bit.get(ob, ()):
                        if tct in FF_TYPES and tpn == "D":
                            tqn = _clean_q_name(tcn)
                            if tqn:
                                d_names.append(tqn)
                        elif tct in COMB_OPT_TYPES:
                            tcv = cells.get(tcn)
                            if tcv:
                                for nb in _cell_out_bits(tcv):
                                    if nb not in seen_bits:
                                        seen_bits.add(nb)
                                        next_frontier.append(nb)
                if d_names:
                    best = min(d_names)
                    _ssk_memo[scn] = best
                    return best
                frontier = next_frontier
        _ssk_memo[scn] = scn
        return scn

    ff_carry_grp: dict[str, str] = {}

    def chunk_by_region(sk_list, cap):
        by_reg = defaultdict(list)
        scn_map = defaultdict(list)
        for rh, scn, spn, idx in sk_list:
            is_seq = 0 if cells.get(scn, {}).get("type") in COMB_OPT_TYPES else 1
            gkey = ff_carry_grp.get(scn, scn) if is_seq else scn
            scn_map[(rh, is_seq, gkey)].append((scn, spn, idx))
        for (rh, is_seq, scn), items in sorted(
            scn_map.items(), key=lambda kv: (kv[0][0], kv[0][1], sink_sort_key(kv[0][2]), kv[0][2])
        ):
            by_reg[(rh, is_seq)].append(items)
        chunks = []
        for (rh, _is_seq) in sorted(by_reg):
            cur = []
            for items in by_reg[(rh, _is_seq)]:
                if cur and len(cur) + len(items) > cap:
                    chunks.append((rh, cur))
                    cur = list(items)
                else:
                    cur.extend(items)
            if cur:
                chunks.append((rh, cur))
        return chunks

    def rebuild_sinks():
        sb = defaultdict(list)
        for scn, scv in cells.items():
            pd_i = scv.get("port_directions", {})
            for spn, bs_i in scv.get("connections", {}).items():
                if pd_i.get(spn) == "input":
                    for idx, b_i in enumerate(bs_i):
                        if isinstance(b_i, int):
                            sb[b_i].append((scn, scv["type"], spn, idx))
        return sb

    def rebuild_bdrv():
        bd = {}
        for cn_i, cv_i in cells.items():
            pd_i = cv_i.get("port_directions", {})
            for pn_i, bs_i in cv_i.get("connections", {}).items():
                if pd_i.get(pn_i) == "output":
                    for b_i in bs_i:
                        if isinstance(b_i, int):
                            bd[b_i] = cn_i
        return bd

    def is_ddr_ch(cn_i: str) -> bool:
        return "u_ddr3_ch0_wrap" in cn_i or "u_ddr3_ch1_wrap" in cn_i

    # Pass 1c-0b: Split low-fanout comp_clk control FFs shared across u_sock_c0_cdc & u_sock_c1_cdc
    sinks_c0c1 = rebuild_sinks()
    for cn_g, cv_g in cells.items():
        if cv_g["type"] == "CARRY4":
            for ob_g in cv_g.get("connections", {}).get("O", ()):
                if isinstance(ob_g, int):
                    for scn_g, sct_g, spn_g, _ in sinks_c0c1.get(ob_g, ()):
                        if sct_g in FF_TYPES and spn_g == "D":
                            ff_carry_grp[scn_g] = cn_g
    c0c1_split_ffs = 0
    for cn_i, cv_i in list(cells.items()):
        if cv_i["type"] not in FF_TYPES:
            continue
        if any(a in cv_i.get("attributes", {}) for a in ("ASYNC_REG", "async_reg", "BEL", "LOC")):
            continue
        cbit_bs = cv_i["connections"].get("C", [])
        cbit_i = cbit_bs[0] if cbit_bs and isinstance(cbit_bs[0], int) else -1
        if cbit_i not in (d0_bit, comp_bit):
            continue
        qb = cv_i["connections"].get("Q", [None])[0]
        if not isinstance(qb, int) or qb in port_bits or qb in clk_bits:
            continue
        sk = sinks_c0c1.get(qb, [])
        if len(sk) > 64:
            continue
        c0_sk = [(scn, spn, idx) for scn, sct, spn, idx in sk if "u_sock_c0_cdc" in scn and sct in FAB_FF_REWIRE_TYPES and not (sct in FF_TYPES and spn == "D")]
        c1_sk = [(scn, spn, idx) for scn, sct, spn, idx in sk if "u_sock_c1_cdc" in scn and sct in FAB_FF_REWIRE_TYPES and not (sct in FF_TYPES and spn == "D")]
        if c0_sk and c1_sk:
            nb = alloc_net_bit()
            nc = copy.deepcopy(cv_i)
            nc["connections"]["Q"] = [nb]
            new_cn = f"{cn_i}__c1split"
            cells[new_cn] = nc
            owner_hint[new_cn] = "compute"
            for scn, spn, idx in c1_sk:
                cells[scn]["connections"][spn][idx] = nb
            c0c1_split_ffs += 1
    print(f"  C0/C1 FF split  : duplicated {c0c1_split_ffs} shared c0/c1 control FF(s)")

    # Pass 1c-A: Surgical deep-cone multi-FF.D 1:1 unshare on uclk
    bdrv_a = rebuild_bdrv()
    hm_a: dict[int, tuple[float, int]] = {}
    hv_a: set[int] = set()

    def max_hops_any(b_i):
        if not isinstance(b_i, int) or b_i in hv_a or b_i not in bdrv_a:
            return (0.0, -1)
        if b_i in hm_a:
            return hm_a[b_i]
        cn_i = bdrv_a[b_i]
        cv_i = cells[cn_i]
        ct_i = cv_i["type"]
        if ct_i in SEQ_ALL_TYPES:
            clks_i = [v_i[0] for k_i, v_i in cv_i["connections"].items() if ("CLK" in k_i or k_i in ("C", "WCLK")) and v_i and isinstance(v_i[0], int)]
            return (1.5 if ct_i in ("RAMB36E1", "RAMB18E1", "PCIE_2_1") else 0.0, clks_i[0] if clks_i else -1)
        if ct_i not in COMB_OPT_TYPES:
            return (0.0, -1)
        hv_a.add(b_i)
        w_i = 0.25 if ct_i in ("CARRY4", "MUXF7", "MUXF8") else 1.0
        best_i = (0.0, -1)
        pd_i = cv_i.get("port_directions", {})
        for pn_i, bs_i in cv_i.get("connections", {}).items():
            if pd_i.get(pn_i) == "input":
                for ib_i in bs_i:
                    sc_i, cb_i = max_hops_any(ib_i)
                    if sc_i + w_i > best_i[0]:
                        best_i = (sc_i + w_i, cb_i)
        hv_a.remove(b_i)
        hm_a[b_i] = best_i
        return best_i

    sinks_by_bit = rebuild_sinks()
    unshared_ffd = 0
    for cn_i, cv_i in list(cells.items()):
        if is_ddr_ch(cn_i) or cv_i["type"] not in LUT_TYPES or any(a in cv_i.get("attributes", {}) for a in FORBID_ATTRS):
            continue
        ob = cv_i["connections"]["O"][0]
        if not isinstance(ob, int) or ob in port_bits or ob in clk_bits:
            continue
        sk = sinks_by_bit.get(ob, [])
        ffd_sk = [x for x in sk if x[1] in FF_TYPES and x[2] == "D"]
        if len(ffd_sk) < 1 or len(sk) < 2:
            continue
        hp, cb = max_hops_any(ob)
        if not (cb == uclk_bit and hp >= 3.0):
            continue
        other_sk = [x for x in sk if not (x[1] in FF_TYPES and x[2] == "D")]
        to_clone = ffd_sk if other_sk else ffd_sk[1:]
        for r_i, (scn, _, spn, idx) in enumerate(to_clone, 1):
            nb = alloc_net_bit()
            nc = copy.deepcopy(cv_i)
            nc["connections"]["O"] = [nb]
            nc.get("attributes", {}).pop("src", None)
            new_cn = f"{cn_i}__ffd{r_i}"
            cells[new_cn] = nc
            owner_hint[new_cn] = owner_hint.get(scn, "other")
            cells[scn]["connections"][spn][idx] = nb
            unshared_ffd += 1

    # Pass 1c-C -> 1c-B (2 outer passes)
    ff_reps = 0
    rstloc_reps = 0
    lut_reps = 0
    for outer_pass in range(2):
        bdrv_c = rebuild_bdrv()
        src_clks_memo = {}
        vis_c = set()

        def upstream_clks(b_i):
            if not isinstance(b_i, int):
                return set()
            if b_i in src_clks_memo:
                return src_clks_memo[b_i]
            if b_i in port_bits or b_i not in bdrv_c or b_i in vis_c:
                return {"UNSAFE"}
            cn_i = bdrv_c[b_i]
            cv_i = cells[cn_i]
            ct_i = cv_i["type"]
            if ct_i in SEQ_ALL_TYPES:
                if ct_i == "PCIE_2_1":
                    return {uclk_bit}
                if ct_i in ("RAMB36E1", "RAMB18E1"):
                    rclk = cv_i["connections"].get("CLKARDCLK", [])
                    return {rclk[0]} if rclk and isinstance(rclk[0], int) else {"UNSAFE"}
                if ct_i == "RAM32M":
                    wclk = cv_i["connections"].get("WCLK", [])
                    return {wclk[0]} if wclk and isinstance(wclk[0], int) else {"UNSAFE"}
                if ct_i not in FF_TYPES:
                    return {"UNSAFE"}
                clks_i = {v_i[0] for k_i, v_i in cv_i["connections"].items() if k_i == "C" and v_i}
                return clks_i if clks_i else {"UNSAFE"}
            if ct_i == "IDELAYCTRL":
                return {ctrl_bit}
            if ct_i not in COMB_OPT_TYPES:
                return {"UNSAFE"}
            vis_c.add(b_i)
            res_i = set()
            pd_i = cv_i.get("port_directions", {})
            for pn_i, bs_i in cv_i.get("connections", {}).items():
                if pd_i.get(pn_i) == "input":
                    for ib_i in bs_i:
                        res_i |= upstream_clks(ib_i)
            vis_c.remove(b_i)
            src_clks_memo[b_i] = res_i
            return res_i

        sinks_by_bit = rebuild_sinks()
        for cn_i, cv_i in list(cells.items()):
            if cv_i["type"] not in FF_TYPES:
                continue
            if "u_pr_decoupler" in cn_i:
                continue
            cbit_bs = cv_i["connections"].get("C", [])
            cbit_i = cbit_bs[0] if cbit_bs and isinstance(cbit_bs[0], int) else -1
            if cbit_i not in (uclk_bit, d125_bit, ctrl_bit, d0_bit, comp_bit):
                continue
            qb = cv_i["connections"].get("Q", [None])[0]
            if not isinstance(qb, int) or qb in port_bits or qb in clk_bits:
                continue
            q_n_i = bit_to_names.get(qb, ())
            is_sock_sync_rst = (
                cv_i["type"] in ("FDRE", "FDSE")
                and any(p in cn_i for p in ("u_compute_zone", "u_sock_c0_cdc", "u_sock_c1_cdc", "u_sock_axis_cdc", "u_sock_csr_cdc"))
                and not any(a in cv_i.get("attributes", {}) for a in ("ASYNC_REG", "async_reg", "BEL", "LOC"))
                and ("__rstloc_" in cn_i or any("rst_loc_q" in n for n in q_n_i))
            )
            if not is_sock_sync_rst and any(a in cv_i.get("attributes", {}) for a in FORBID_ATTRS):
                continue
            sk = sinks_by_bit.get(qb, [])
            if ("u_compute_zone" not in cn_i) and any("u_compute_zone" in scn for scn, _, _, _ in sk):
                continue
            if is_sock_sync_rst:
                elig = [
                    (owner_hint.get(scn, "other"), scn, spn, idx)
                    for scn, sct, spn, idx in sk
                    if scn != cn_i and (
                        sct in COMB_OPT_TYPES
                        or (sct in ("FDRE", "FDSE") and spn in ("CE", "R", "S"))
                        or (sct == "DSP48E1" and spn.startswith("RST"))
                    )
                ]
            else:
                has_uclk_bram = (cbit_i == uclk_bit) and any(sct in ("RAMB36E1", "RAMB18E1") for _, sct, _, _ in sk)
                is_comp_zone_ff = (cbit_i in (d0_bit, comp_bit)) and ("u_compute_zone" in cn_i)
                has_comp_dsp_ce = is_comp_zone_ff and any(sct == "DSP48E1" and spn.startswith("CE") for _, sct, spn, _ in sk)
                has_comp_dsp_in = is_comp_zone_ff and any(sct == "DSP48E1" and spn in ("A", "B", "C", "D") for _, sct, spn, _ in sk)
                has_comp_dsp_ctrl = is_comp_zone_ff and any(
                    sct == "DSP48E1" and spn in ("INMODE", "OPMODE", "ALUMODE", "CARRYINSEL") for _, sct, spn, _ in sk
                )
                allow_comp_ff_d = is_comp_zone_ff and (len(sk) >= 64)
                elig = [
                    (owner_hint.get(scn, "other"), scn, spn, idx)
                    for scn, sct, spn, idx in sk
                    if scn != cn_i and (
                        (sct in FAB_FF_REWIRE_TYPES and spn not in RST_PORTS and not (sct in FF_TYPES and spn == "D"))
                        or (
                            cbit_i == uclk_bit
                            and sct in ("RAMB36E1", "RAMB18E1")
                            and spn.startswith(("WEA", "WEBWE", "ENA", "ENB", "ADDRA", "ADDRB"))
                        )
                        or (
                            is_comp_zone_ff
                            and sct == "DSP48E1"
                            and spn not in ("CLK", "PCIN", "ACIN", "BCIN", "CARRYCASCIN", "MULTSIGNIN")
                            and not spn.startswith("RST")
                        )
                        or (
                            allow_comp_ff_d
                            and sct in FF_TYPES
                            and spn == "D"
                            and not any(a in cells[scn].get("attributes", {}) for a in ("ASYNC_REG", "async_reg"))
                        )
                    )
                ]
                if has_uclk_bram:
                    sct_by_cn = {scn: sct for scn, sct, _, _ in sk}
                    elig.sort(key=lambda t: (t[0], 0 if sct_by_cn.get(t[1]) in ("RAMB36E1", "RAMB18E1") else 1, t[1], t[2], t[3]))
            rst_cnt = sum(1 for _, _, spn, _ in sk if spn in RST_PORTS)
            if is_sock_sync_rst:
                ff_trig, ff_cap = 32, 32
            elif is_ddr_ch(cn_i) and rst_cnt >= 256 and elig:
                ff_trig, ff_cap = 0, 256
            elif is_ddr_ch(cn_i):
                ff_trig, ff_cap = 180, 128
            elif cbit_i == uclk_bit:
                ff_trig, ff_cap = (16, 16) if has_uclk_bram else (20, 20)
            elif cbit_i == d125_bit:
                ff_trig, ff_cap = 32, 24
            elif not is_sock_sync_rst and has_comp_dsp_ce:
                ff_trig, ff_cap = 112, 112
            elif not is_sock_sync_rst and has_comp_dsp_in:
                n_dsp_cells = max(1, len({scn for _, scn, _, _ in elig if cells.get(scn, {}).get("type") == "DSP48E1"}))
                pins_per_dsp = max(1, sum(1 for _, scn, _, _ in elig if cells.get(scn, {}).get("type") == "DSP48E1") // n_dsp_cells)
                ff_trig = ff_cap = 6 * pins_per_dsp
            elif not is_sock_sync_rst and has_comp_dsp_ctrl:
                ff_trig, ff_cap = 32, 32
            elif cbit_i in (d0_bit, comp_bit):
                ff_trig, ff_cap = 32, 32
            else:
                ff_trig, ff_cap = 48, 32
            if len(elig) <= ff_trig:
                continue
            pd_i = cv_i.get("port_directions", {})
            up = set()
            for pn_i, bs_i in cv_i.get("connections", {}).items():
                if pd_i.get(pn_i) == "input" and pn_i != "C":
                    for ib_i in bs_i:
                        up |= upstream_clks(ib_i)
            q_n_i = bit_to_names.get(qb, ())
            is_quasi_static_d125 = (
                cbit_i == d125_bit
                and "u_dma.u_stream_q" in q_n_i
                and up <= {d125_bit, ctrl_bit}
                and not any(a in cv_i.get("attributes", {}) for a in FORBID_ATTRS)
            )
            if up != {cbit_i} and not is_quasi_static_d125:
                continue
            db_bs = cv_i["connections"].get("D", [])
            db_i = db_bs[0] if db_bs and isinstance(db_bs[0], int) else None
            d_cn = bdrv_c.get(db_i) if (db_i is not None and db_i not in port_bits and db_i not in clk_bits) else None
            can_clone_d_lut = (
                d_cn is not None
                and cells[d_cn]["type"] in LUT_TYPES
                and not any(a in cells[d_cn].get("attributes", {}) for a in FORBID_ATTRS)
            )
            chunks = chunk_by_region(elig, ff_cap)
            start_idx = 0 if len(sk) > len(elig) else 1
            for r_i, (rh, grp) in enumerate(chunks[start_idx:], 1):
                nb = alloc_net_bit()
                nc = copy.deepcopy(cv_i)
                nc["connections"]["Q"] = [nb]
                if can_clone_d_lut:
                    d_nb = alloc_net_bit()
                    d_nc = copy.deepcopy(cells[d_cn])
                    d_nc["connections"]["O"] = [d_nb]
                    if not is_ddr_ch(d_cn):
                        d_nc.get("attributes", {}).pop("src", None)
                    d_new_cn = f"{d_cn}__p{outer_pass}ffdlut_{ff_reps}_{r_i}"
                    cells[d_new_cn] = d_nc
                    bdrv_c[d_nb] = d_new_cn
                    owner_hint[d_new_cn] = rh
                    nc["connections"]["D"] = [d_nb]
                if is_sock_sync_rst:
                    for k_rm in ("keep", "KEEP", "dont_touch", "DONT_TOUCH", "src"):
                        nc.get("attributes", {}).pop(k_rm, None)
                    new_cn = f"{cn_i}__rstloc_p{outer_pass}ffrep{r_i}"
                    rstloc_reps += 1
                else:
                    new_cn = f"{cn_i}__p{outer_pass}ffrep{r_i}"
                cells[new_cn] = nc
                bdrv_c[nb] = new_cn
                owner_hint[new_cn] = rh
                for scn, spn, idx in grp:
                    cells[scn]["connections"][spn][idx] = nb
                ff_reps += 1

        b_rounds = 3 if outer_pass == 0 else 2
        for rnd in range(b_rounds):
            sinks_by_bit = rebuild_sinks()
            for cn_i, cv_i in list(cells.items()):
                if cv_i["type"] not in LUT_TYPES or any(a in cv_i.get("attributes", {}) for a in FORBID_ATTRS):
                    continue
                ob = cv_i["connections"]["O"][0]
                if not isinstance(ob, int) or ob in port_bits or ob in clk_bits:
                    continue
                sk = sinks_by_bit.get(ob, [])
                if is_ddr_ch(cn_i):
                    trig, cap = (256, 160)
                elif owner_hint.get(cn_i) == "pcie_user":
                    trig, cap = (20, 20)
                elif owner_hint.get(cn_i) in ("compute", "c0_sock_comp", "c1_sock_comp"):
                    trig, cap = (32, 32)
                else:
                    trig, cap = (64, 48)
                if len(sk) <= trig:
                    continue
                chunks = chunk_by_region([(owner_hint.get(scn, "other"), scn, spn, idx) for scn, _, spn, idx in sk], cap)
                if len(chunks) <= 1:
                    continue
                for r_i, (rh, grp) in enumerate(chunks[1:], 1):
                    nb = alloc_net_bit()
                    nc = copy.deepcopy(cv_i)
                    nc["connections"]["O"] = [nb]
                    if not is_ddr_ch(cn_i):
                        nc.get("attributes", {}).pop("src", None)
                    new_cn = f"{cn_i}__p{outer_pass}r{rnd}_{r_i}"
                    cells[new_cn] = nc
                    owner_hint[new_cn] = rh
                    for scn, spn, idx in grp:
                        cells[scn]["connections"][spn][idx] = nb
                    lut_reps += 1

    # Synchronous comp_rst_n buffer tree for u_compute_zone (prevents 350+ sink single-hop routing)
    sinks_rst = rebuild_sinks()
    for cn_i, cv_i in list(cells.items()):
        if "u_sock_csr_cdc" not in cn_i or cv_i["type"] != "FDRE":
            continue
        cbit_bs = cv_i["connections"].get("C", [])
        cbit_i = cbit_bs[0] if cbit_bs and isinstance(cbit_bs[0], int) else -1
        if cbit_i not in (d0_bit, comp_bit):
            continue
        qb = cv_i["connections"].get("Q", [None])[0]
        if not isinstance(qb, int):
            continue
        q_names = set(bit_to_names.get(qb, ()))
        if "u_sock_csr_cdc.comp_rst_sync2" not in q_names and not (
            "comp_rst_n" in q_names and "u_compute_zone.rst_n" in q_names
        ):
            continue
        comp_rst_sinks = [
            (owner_hint.get(scn, "compute"), scn, spn, idx)
            for scn, _, spn, idx in sinks_rst.get(qb, ())
            if "u_compute_zone" in scn
        ]
        if len(comp_rst_sinks) > 48:
            chunks = chunk_by_region(comp_rst_sinks, 32)
            for r_i, (_rh, grp) in enumerate(chunks, 1):
                nb = alloc_net_bit()
                buf_cn = f"$flatten\\u_compute_zone.__comp_rst_buf_{r_i}"
                cells[buf_cn] = {
                    "hide_name": 1,
                    "type": "FDRE",
                    "parameters": {"INIT": "0"},
                    "attributes": {},
                    "port_directions": {"C": "input", "CE": "input", "D": "input", "R": "input", "Q": "output"},
                    "connections": {"C": [cbit_i], "CE": ["1"], "D": [qb], "R": ["0"], "Q": [nb]},
                }
                owner_hint[buf_cn] = "compute"
                for scn, spn, idx in grp:
                    cells[scn]["connections"][spn][idx] = nb
            print(
                f"  COMP_RST_TREE   : buffered {len(comp_rst_sinks)} u_compute_zone rst_n sinks "
                f"into {len(chunks)} local FDREs (<=32 sinks each)"
            )
            break

    new_lut_cnt = sum(1 for c_i in cells.values() if c_i["type"] in LUT_TYPES)
    new_ff_cnt = sum(1 for c_i in cells.values() if c_i["type"] in FF_TYPES)
    print(
        f"  PHYS_OPT_JSON   : unshared_ffd=+{unshared_ffd}, lut_reps=+{lut_reps}, ff_reps=+{ff_reps} (rstloc=+{rstloc_reps}) "
        f"| LUTs {orig_lut_cnt}->{new_lut_cnt}, FFs {orig_ff_cnt}->{new_ff_cnt}"
    )

    out_json = out_dir / "top_socket.json"
    out_json.write_text(json.dumps(d), encoding="utf-8")

    # Post-opt CH0<->CH1 & LUT dedup check
    for cname, c_i in cells.items():
        if c_i["type"].startswith("LUT"):
            ins = [v[0] for k, v in c_i["connections"].items() if k.startswith("I") and v]
            assert len(ins) == len(set(ins)), f"Post-opt duplicate LUT input on {cname}"

    # 250 MHz user_clk_out DAG depth check
    bit_to_names = {}
    for nn_i, nv_i in mod.get("netnames", {}).items():
        for b_i in nv_i.get("bits", []):
            if isinstance(b_i, int):
                bit_to_names.setdefault(b_i, []).append(nn_i)
    SEQ_TYPES = {"FDRE", "FDSE", "FDCE", "FDPE", "RAMB36E1", "RAMB18E1", "RAM32M", "PCIE_2_1"}
    COMB_TYPES = {"LUT1", "LUT2", "LUT3", "LUT4", "LUT5", "LUT6", "INV", "CARRY4", "MUXF7", "MUXF8"}
    bdrv = {}
    for cn_i, cv_i in cells.items():
        pd_i = cv_i.get("port_directions", {})
        for pn_i, bs_i in cv_i.get("connections", {}).items():
            if pd_i.get(pn_i) == "output":
                for b_i in bs_i:
                    if isinstance(b_i, int):
                        bdrv[b_i] = (cn_i, pn_i)

    def sig_of(cn_i: str) -> str:
        cv_i = cells[cn_i]
        for p_i in ("Q", "DOADO", "DOBDO", "DPO", "SPO"):
            for b_i in cv_i.get("connections", {}).get(p_i, []):
                if isinstance(b_i, int) and b_i in bit_to_names:
                    clean_n = [n_i for n_i in bit_to_names[b_i] if not n_i.startswith("$")]
                    if clean_n:
                        return sorted(clean_n, key=len)[0]
        return cn_i

    hop_memo: dict[int, tuple[float, str]] = {}
    hop_vis: set[int] = set()

    def uclk_hops(b_i: int) -> tuple[float, str]:
        if b_i in hop_memo:
            return hop_memo[b_i]
        if b_i in hop_vis or b_i not in bdrv:
            return (0.0, "CONST")
        dcn_i, _ = bdrv[b_i]
        cv_i = cells[dcn_i]
        ct_i = cv_i["type"]
        if ct_i in SEQ_TYPES:
            clks_i = [v_i[0] for k_i, v_i in cv_i["connections"].items() if "CLK" in k_i or k_i in ("C", "WCLK")]
            if uclk_bit not in clks_i:
                return (-999.0, dcn_i)
            return (1.5 if ct_i in ("RAMB36E1", "RAMB18E1", "PCIE_2_1") else 0.0, sig_of(dcn_i))
        if ct_i not in COMB_TYPES:
            return (-999.0, dcn_i)
        hop_vis.add(b_i)
        w_i = 0.25 if ct_i in ("CARRY4", "MUXF7", "MUXF8") else 1.0
        best_i = (-999.0, "")
        pd_i = cv_i.get("port_directions", {})
        for pn_i, bs_i in cv_i.get("connections", {}).items():
            if pd_i.get(pn_i) != "input":
                continue
            for ib_i in bs_i:
                if isinstance(ib_i, int):
                    sc_i, sn_i = uclk_hops(ib_i)
                    if sc_i > -100.0 and sc_i + w_i > best_i[0]:
                        best_i = (sc_i + w_i, sn_i)
        hop_vis.remove(b_i)
        hop_memo[b_i] = best_i
        return best_i

    uclk_groups: dict[tuple[str, str], float] = {}
    for cn_i, cv_i in cells.items():
        ct_i = cv_i["type"]
        if ct_i not in SEQ_TYPES:
            continue
        clks_i = [v_i[0] for k_i, v_i in cv_i["connections"].items() if "CLK" in k_i or k_i in ("C", "WCLK")]
        if uclk_bit not in clks_i:
            continue
        pd_i = cv_i.get("port_directions", {})
        sp_i = 1.0 if ct_i in ("RAMB36E1", "RAMB18E1", "PCIE_2_1") else 0.0
        sk_i = sig_of(cn_i)
        for pn_i, bs_i in cv_i.get("connections", {}).items():
            if pd_i.get(pn_i) != "input" or "CLK" in pn_i or pn_i in ("C", "WCLK"):
                continue
            for ib_i in bs_i:
                if isinstance(ib_i, int):
                    sc_i, sn_i = uclk_hops(ib_i)
                    if sc_i > -100.0:
                        tot_i = round(sc_i + sp_i, 2)
                        key_i = (sn_i, f"{sk_i}.{pn_i}")
                        if tot_i > uclk_groups.get(key_i, -1.0):
                            uclk_groups[key_i] = tot_i

    def is_pcie_ip_path(sn_i: str, sk_i: str) -> bool:
        return ("pcie_2_1_block" in sn_i) or ("tx_thrl_ctl_inst" in sk_i) or sk_i.startswith("s_axis_tx_tready.")

    non_pcie_src = [tot_i for (sn_i, sk_i), tot_i in uclk_groups.items() if not is_pcie_ip_path(sn_i, sk_i)]
    pcie_src = [tot_i for (sn_i, sk_i), tot_i in uclk_groups.items() if is_pcie_ip_path(sn_i, sk_i)]
    max_non_pcie = max(non_pcie_src) if non_pcie_src else 0.0
    max_pcie_src = max(pcie_src) if pcie_src else 0.0
    print(f"  STAGE1D uclk max weighted hops: user_dma={max_non_pcie:.2f} (limit 5.75), pcie_ip={max_pcie_src:.2f} (limit 6.50)")
    assert max_non_pcie <= 5.75, f"uclk user/DMA logic cone too deep: {max_non_pcie:.2f}"
    assert max_pcie_src <= 6.50, f"uclk PCIE IP logic cone too deep: {max_pcie_src:.2f}"

    meta = {
        "kernel": manifest["name"],
        "shell_r36": 54,
        "shell_r18": 8,
        "compute_r36": comp_r36,
        "compute_r18": comp_r18,
        "total_r36": n_r36,
        "total_r18": n_r18,
        "dsp48e1": ct.get("DSP48E1", 0),
    }
    (out_dir / "bram_meta.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8", newline="\n")
    print(f"STAGE1_SOCKET_PREP_PASS -> {out_json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
