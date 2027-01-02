#!/usr/bin/env python3
"""Unit tests for tools/gen_partial_bit.py (stdlib unittest; no pytest required)."""
from __future__ import annotations

import importlib.util
from pathlib import Path
import struct
import sys
import unittest

THIS_DIR = Path(__file__).resolve().parent
REPO_ROOT = THIS_DIR.parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

import gen_partial_bit as gpb  # noqa: E402


def _load_host_crc_fn():
    """Load compute_xilinx_7s_crc from host/pcie_update_and_boot.py without importing Win32 driver."""
    src_path = REPO_ROOT / "host" / "pcie_update_and_boot.py"
    text = src_path.read_text(encoding="utf-8")
    ns: dict = {"struct": struct}
    marker_start = text.index("def _make_crc_tables()")
    marker_end = text.index("def patch_bitstream_for_multiboot_crc(")
    exec(text[marker_start:marker_end], ns)
    ns["_CRC_TBL8"], ns["_CRC_TBL5"] = ns["_make_crc_tables"]()
    return ns["compute_xilinx_7s_crc"]


def _synthetic_tilegrid() -> dict:
    tg = {}
    # Valid CLB window gx=98..114, gy=209..259 -> (0,1,0,38..45)
    for idx, col in enumerate(range(38, 46)):
        gx_clb = 98 + idx * 2 + (1 if idx >= 2 else 0)
        gx_int = gx_clb + (1 if idx % 2 == 0 else -1)
        ba = gpb.make_far(0, 1, 0, col, 0)
        tg[f"CLB_C{col}_Y0"] = {"type": "CLBLM_L" if idx % 2 == 0 else "CLBLL_R", "grid_x": gx_clb, "grid_y": 210, "bits": {"CLB_IO_CLK": {"baseaddr": f"0x{ba:08X}", "frames": 36}}}
        tg[f"INT_C{col}_Y0"] = {"type": "INT_L" if idx % 2 == 0 else "INT_R", "grid_x": gx_int, "grid_y": 210, "bits": {"CLB_IO_CLK": {"baseaddr": f"0x{ba:08X}", "frames": 28}}}
        tg[f"HCLK_L_X{gx_clb}Y182"] = {"type": "HCLK_L" if idx % 2 == 0 else "HCLK_R", "grid_x": gx_clb, "grid_y": 234, "bits": {"CLB_IO_CLK": {"baseaddr": f"0x{ba:08X}", "frames": 26}}}
    # Forbidden infrastructure tiles outside window
    tg["CFG_CENTER_MID_X61Y188"] = {"type": "CFG_CENTER_MID", "grid_x": 61, "grid_y": 228, "bits": {"CLB_IO_CLK": {"baseaddr": f"0x{gpb.make_far(0,1,0,24):08X}", "frames": 30}}}
    tg["CLK_BUFG_BOT_R_X155Y204"] = {"type": "CLK_BUFG_BOT_R", "grid_x": 155, "grid_y": 212, "bits": {"CLB_IO_CLK": {"baseaddr": f"0x{gpb.make_far(0,1,0,61):08X}", "frames": 28}}}
    tg["PCIE_BOT_X279Y219"] = {"type": "PCIE_BOT", "grid_x": 279, "grid_y": 197, "bits": {"CLB_IO_CLK": {"baseaddr": f"0x{gpb.make_far(0,0,0,111):08X}", "frames": 28}}}
    # A tile outside window sharing col=40 (for partial-column bleed rejection test)
    tg["BLEED_COL40"] = {"type": "CLBLM_L", "grid_x": 103, "grid_y": 265, "bits": {"CLB_IO_CLK": {"baseaddr": f"0x{gpb.make_far(0,1,0,40):08X}", "frames": 36}}}
    return tg


class TestGenPartialBit(unittest.TestCase):
    def test_validate_window_synthetic_ok(self):
        tg = _synthetic_tilegrid()
        tg.pop("BLEED_COL40")
        rep = gpb.analyze_window(tg, (98, 209, 114, 259))
        self.assertTrue(rep["valid"], rep["errors"])
        self.assertEqual(len(rep["columns"]), 8)
        self.assertEqual(rep["total_frames"], 288)
        self.assertEqual(rep["payload_bytes"], 288 * 101 * 4)
        self.assertEqual(rep["bt1_column_count"], 0)
        self.assertEqual(rep["dsp_tile_count"], 0)
        self.assertEqual(rep["shared_columns"], {})

    def test_validate_window_rejects_cfg_center_and_clk_bufg(self):
        tg = _synthetic_tilegrid()
        tg.pop("BLEED_COL40")
        rep_cfg = gpb.analyze_window(tg, (60, 209, 114, 259))
        self.assertFalse(rep_cfg["valid"])
        self.assertTrue(any("CFG_CENTER_MID" in e for e in rep_cfg["errors"]))

        rep_bufg = gpb.analyze_window(tg, (98, 209, 160, 259))
        self.assertFalse(rep_bufg["valid"])
        self.assertTrue(any("CLK_BUFG_BOT_R" in e for e in rep_bufg["errors"]))

    def test_validate_window_rejects_partial_column_bleed(self):
        tg = _synthetic_tilegrid()
        rep = gpb.analyze_window(tg, (98, 209, 114, 259))
        self.assertFalse(rep["valid"])
        self.assertTrue(any("shares frame column" in e for e in rep["errors"]))
        self.assertIn("(0, 1, 0, 40)", rep["shared_columns"])

    def test_merge_fasm_ownership_and_hclk_protection(self):
        win_tiles = {"CLBLM_L_X54Y150", "HCLK_L_X99Y182"}
        harness = [
            "CLBLL_R_X10Y10.SLICEL_X0.A6LUT.INIT[0]",
            "CLBLM_L_X54Y150.SLICEL_X0.B6LUT.INIT[0]",
            "HCLK_L_X99Y182.HCLK_LEAF_CLK_B_TOP0.HCLK_CK_BUFHCLK0",
            "HCLK_L_X99Y182.ENABLE_BUFFER.HCLK_CK_BUFHCLK0",
        ]
        win_ok = [
            "CLBLM_L_X54Y150.SLICEL_X0.C6LUT.INIT[0]",
            "HCLK_L_X99Y182.HCLK_LEAF_CLK_B_TOP0.HCLK_CK_BUFHCLK0",  # identical static OK
            "HCLK_L_X99Y182.HCLK_LEAF_CLK_B_TOP1.HCLK_CK_BUFHCLK2",  # comp_clk leaf OK
        ]
        merged, stats = gpb.merge_fasm_text(harness, win_ok, win_tiles, comp_clk_tracks={2})
        self.assertIn("CLBLL_R_X10Y10.SLICEL_X0.A6LUT.INIT[0]", merged)
        self.assertIn("HCLK_L_X99Y182.ENABLE_BUFFER.HCLK_CK_BUFHCLK0", merged)
        self.assertIn("HCLK_L_X99Y182.HCLK_LEAF_CLK_B_TOP1.HCLK_CK_BUFHCLK2", merged)
        self.assertNotIn("CLBLM_L_X54Y150.SLICEL_X0.B6LUT.INIT[0]", merged)
        self.assertEqual(stats["window_hclk_leaves_added"], 1)

        with self.assertRaises(ValueError):
            gpb.merge_fasm_text(harness, ["CLBLL_R_X10Y10.SLICEL_X0.A6LUT.INIT[0]"], win_tiles)

        with self.assertRaises(ValueError):
            gpb.merge_fasm_text(harness, ["HCLK_L_X99Y182.ENABLE_BUFFER.HCLK_CK_BUFHCLK3"], win_tiles, comp_clk_tracks={2})

        with self.assertRaises(ValueError):
            gpb.merge_fasm_text(harness, ["HCLK_L_X99Y182.HCLK_CK_IN.GCLK0"], win_tiles)

        with self.assertRaises(ValueError):
            gpb.merge_fasm_text(
                harness,
                ["HCLK_L_X99Y182.HCLK_LEAF_CLK_B_TOP1.HCLK_CK_BUFHCLK4"],
                win_tiles,
                comp_clk_tracks={2},
            )

    def test_gen_partial_crc_flush_blank_and_host_crosscheck(self):
        cols = [{"bt": 0, "half": 1, "row": 0, "col": c, "frames": 36} for c in range(38, 46)]
        far_in = gpb.make_far(0, 1, 0, 38, 0)
        far_out = gpb.make_far(0, 1, 0, 24, 0)
        harness = {far_out: [0x12345678] + [0] * 100}
        # Leave cols 39..45 blank to verify zero-fill!
        merged = {
            far_out: [0x12345678] + [0] * 100,
            far_in: [0xCAFEBABE] + [0xA5A50000 + i for i in range(100)],
        }
        words, audit = gpb.build_partial_stream(harness, merged, cols, idcode=0x03751093)
        self.assertEqual(audit["total_frames"], 288)
        self.assertEqual(audit["blank_zero_filled_frames"], 287)
        self.assertEqual(audit["flush_words_total"], 101)
        self.assertEqual(audit["outside_diff_frames"], 0)
        self.assertEqual(audit["segment_count"], 1)
        self.assertTrue(audit["crc_checks"][0]["matched"])

        # Confirm exact 2-frame flush padding exists at end of Type-2 FDRI payload
        fdri_idx = words.index(gpb.type1_hdr(gpb.OP_WR, gpb.REG_FDRI, 0))
        t2_hdr = words[fdri_idx + 1]
        t2_cnt = t2_hdr & 0x07FFFFFF
        self.assertEqual(t2_cnt, 288 * 101 + 101)
        payload = words[fdri_idx + 2 : fdri_idx + 2 + t2_cnt]
        self.assertEqual(payload[-101:], [0] * 101)
        self.assertEqual(payload[0], 0xCAFEBABE)
        self.assertEqual(payload[101:202], [0] * 101)  # blank frame zero-filled

        # Cross-check CRC32C against host/pcie_update_and_boot.py!
        host_crc_fn = _load_host_crc_fn()
        raw = gpb.words_to_bytes(words)
        _end_crc, host_checks = host_crc_fn(raw)
        self.assertEqual(len(host_checks), 1)
        self.assertEqual(host_checks[0][1], host_checks[0][2])

        # Verify preamble & DESYNC trailer
        self.assertEqual(words[:10], [0xFFFFFFFF] * 8 + [0xAA995566, 0x20000000])
        self.assertEqual(words[-18:], [0x30008001, 0x0000000D] + [0x20000000] * 16)

    def test_gen_partial_rejects_out_of_window_diff(self):
        cols = [{"bt": 0, "half": 1, "row": 0, "col": 38, "frames": 36}]
        far_out = gpb.make_far(0, 1, 0, 24, 5)
        harness = {far_out: [0] * 101}
        merged = {far_out: [1] + [0] * 100}
        with self.assertRaises(ValueError):
            gpb.build_partial_stream(harness, merged, cols)

    def test_audit_rejects_forbidden_commands_and_regs(self):
        allowed = {(0, 1, 0, 38)}
        bad_cmd = [0xFFFFFFFF, 0xAA995566, 0x30008001, gpb.CMD_IPROG]
        with self.assertRaises(AssertionError):
            gpb.audit_partial_words(bad_cmd, allowed)
        bad_grestore = [0xFFFFFFFF, 0xAA995566, 0x30008001, gpb.CMD_GRESTORE]
        with self.assertRaises(AssertionError):
            gpb.audit_partial_words(bad_grestore, allowed)
        bad_cor0 = [0xFFFFFFFF, 0xAA995566, gpb.type1_hdr(gpb.OP_WR, gpb.REG_COR0, 1), 0]
        with self.assertRaises(AssertionError):
            gpb.audit_partial_words(bad_cor0, allowed)

    def test_readback_packet_idcode_stat(self):
        pkts = gpb.build_readback_packet("both")
        self.assertIn(0x28018001, pkts)  # IDCODE read
        self.assertIn(0x2800E001, pkts)  # STAT read
        self.assertEqual(pkts[:4], [0xFFFFFFFF, 0xFFFFFFFF, 0xAA995566, 0x20000000])

    @unittest.skipUnless(gpb.DEFAULT_TILEGRID.is_file(), "prjxray xc7k480t tilegrid.json not mounted")
    def test_real_xc7k480t_tilegrid(self):
        tg = gpb.load_tilegrid(gpb.DEFAULT_TILEGRID)
        rep = gpb.analyze_window(tg, (98, 209, 114, 259))
        self.assertTrue(rep["valid"], rep["errors"])
        self.assertEqual(rep["tile_count"], 867)
        self.assertEqual(rep["total_frames"], 288)
        self.assertEqual([c["col"] for c in rep["columns"]], list(range(38, 46)))
        self.assertEqual(rep["bt1_column_count"], 0)
        self.assertEqual(rep["dsp_tile_count"], 0)
        self.assertEqual(rep["shared_columns"], {})

        # Reject window touching CFG_CENTER_MID (gx=61) or CLK_BUFG (gx=155)
        self.assertFalse(gpb.analyze_window(tg, (60, 209, 114, 259))["valid"])
        self.assertFalse(gpb.analyze_window(tg, (98, 209, 156, 259))["valid"])


    def test_normalize_netlist_cells(self):
        nl = {
            "modules": {
                "top": {
                    "attributes": {"top": "00000000000000000000000000000001"},
                    "cells": {
                        "$flatten\\u_compute_zone.$abc$1": {"type": "LUT6"},
                        "u_compute_zone.u_dsp": {"type": "DSP48E1"},
                        "u_compute_zone": {"type": "$scopeinfo"},
                        "u_pr_decoupler.q": {"type": "FDRE"},
                    },
                }
            }
        }
        summary = gpb.normalize_netlist_cells(nl, prefix="u_compute_zone.")
        self.assertEqual(summary["top"], "top")
        self.assertEqual(summary["renamed_count"], 1)
        self.assertEqual(summary["already_prefixed_count"], 1)
        self.assertEqual(summary["total_matching_prefix"], 2)
        self.assertEqual(summary["scopeinfo_count"], 1)
        cells = nl["modules"]["top"]["cells"]
        self.assertIn("u_compute_zone.$abc$1", cells)
        self.assertIn("u_compute_zone.u_dsp", cells)
        self.assertIn("u_compute_zone", cells)
        self.assertIn("u_pr_decoupler.q", cells)
        self.assertFalse(any(k.startswith("$flatten\\u_compute_zone.") for k in cells))

        # Collision detection
        bad = {
            "modules": {
                "top": {
                    "cells": {
                        "$flatten\\u_compute_zone.x": {"type": "LUT2"},
                        "u_compute_zone.x": {"type": "LUT3"},
                    }
                }
            }
        }
        with self.assertRaises(ValueError):
            gpb.normalize_netlist_cells(bad, prefix="u_compute_zone.")


    def test_build_window_netlist_pinning_replicas_and_reentry(self):
        block = {
            "modules": {
                "compute_kernel_top": {
                    "attributes": {"keep_hierarchy": "yes"},
                    "ports": {
                        "clk": {"direction": "input", "bits": [2]},
                        "rst_n": {"direction": "input", "bits": [3]},
                        "i_csr_wdata": {"direction": "input", "bits": [4, 5]},
                        "o_csr_ack": {"direction": "output", "bits": [6]},
                        "i_m0_req_ready": {"direction": "input", "bits": [7]},  # unused
                    },
                    "cells": {
                        "u_ff": {
                            "type": "FDRE",
                            "attributes": {"keep_hierarchy": "yes"},
                            "connections": {"C": [2], "R": [3], "D": [4], "CE": [5], "Q": [6]},
                        }
                    },
                }
            }
        }
        harness = {
            "modules": {
                "ypcb_pcie_x8_dual_ddr3_socket_top": {
                    "netnames": {
                        "comp_clk": {"bits": [100]},
                        "kd_rst_n": {"bits": [101]},
                        "kd_csr_wdata": {"bits": [102, 103]},
                        "kd_csr_ack": {"bits": [104]},
                        "kd_m0_req_ready": {"bits": [105]},
                        "$flatten\\u_pr_decoupler.rep1_q": {"bits": [200]},
                    },
                    "cells": {
                        "u_compute_zone.u_ff": {
                            "type": "FDRE",
                            "connections": {"C": [100], "R": [101], "D": [102], "CE": [103], "Q": [104]},
                        }
                    },
                }
            }
        }
        window_map = {
            "wires": {
                "T/CLK": "N_CLK",
                "T/RST": "N_RST",
                "T/WD0": "N_WD0",
                "T/WD0_DUP": "N_WD0_DUP",
                "T/WD0_REP1": "N_WD0_REP1",
                "T/WD1": "N_WD1",
                "T/ACK": "N_ACK",
                "T/REENT": "N_REENT",
                "T/M0": "N_M0",
            },
            "nodes": {
                "N_CLK": {"in": "X0Y0/PIN.CLK", "out": "X0Y0/POUT.CLK"},
                "N_RST": {"in": "X0Y0/PIN.RST", "out": "X0Y0/POUT.RST"},
                "N_WD0": {"in": "X0Y0/PIN.WD0", "out": "X0Y0/POUT.WD0"},
                "N_WD0_DUP": {"in": "X0Y0/PIN.WD0_DUP", "out": "X0Y0/POUT.WD0_DUP"},
                "N_WD0_REP1": {"in": "X0Y0/PIN.WD0_REP1", "out": "X0Y0/POUT.WD0_REP1"},
                "N_WD1": {"in": "X0Y0/PIN.WD1", "out": "X0Y0/POUT.WD1"},
                "N_ACK": {"in": "X0Y0/PIN.ACK", "out": "X0Y0/POUT.ACK"},
                "N_REENT": {"in": "X0Y0/PIN.REENT", "out": "X0Y0/POUT.REENT"},
                "N_M0": {"in": "X0Y0/PIN.M0", "out": "X0Y0/POUT.M0"},
            },
        }
        iface = [
            "comp_clk\tin\tT/CLK",
            "kd_rst_n\tin\tT/RST",
            "kd_csr_wdata[0]\tin\tT/WD0",
            "kd_csr_wdata[0]\tin\tT/WD0_DUP",
            "$flatten\\u_pr_decoupler.rep1_q\tin\tT/WD0_REP1",
            "kd_csr_wdata[1]\tin\tT/WD1",
            "kd_csr_ack\tout\tT/ACK",
            "kd_csr_wdata[1]\treentry\tT/REENT",
            "kd_m0_req_ready\tin\tT/M0",
        ]
        out_nl, reserve, rep = gpb.build_window_netlist(block, harness, iface, window_map)
        bmod = out_nl["modules"]["compute_kernel_top"]
        self.assertEqual(bmod["ports"], {})
        self.assertNotIn("keep_hierarchy", bmod["attributes"])
        self.assertNotIn("keep_hierarchy", bmod["cells"]["u_ff"]["attributes"])
        cells = bmod["cells"]
        self.assertEqual(cells["partpin_in_clk_0"]["type"], "PARTPIN_IN")
        self.assertEqual(cells["partpin_in_clk_0"]["connections"], {"O": [2]})
        self.assertEqual(cells["partpin_in_clk_0"]["attributes"]["BEL"], "X0Y0/PIN.CLK")
        self.assertEqual(cells["partpin_in_i_csr_wdata_0"]["attributes"]["BEL"], "X0Y0/PIN.WD0")
        self.assertEqual(cells["partpin_out_o_csr_ack_0"]["type"], "PARTPIN_OUT")
        self.assertEqual(cells["partpin_out_o_csr_ack_0"]["connections"], {"I": [6]})
        self.assertEqual(cells["partpin_out_o_csr_ack_0"]["attributes"]["BEL"], "X0Y0/POUT.ACK")
        self.assertNotIn("partpin_in_i_m0_req_ready_0", cells)
        self.assertEqual(
            set(reserve),
            {"X0Y0/PIN.WD0_DUP", "X0Y0/PIN.WD0_REP1", "X0Y0/PIN.REENT", "X0Y0/PIN.M0"},
        )
        pinned_bels = {r["bel"] for r in rep["pinned"]}
        self.assertFalse(pinned_bels & set(reserve))
        self.assertEqual(rep["used_port_bits_pinned"], 5)
        self.assertEqual(rep["unused_port_bits_skipped"], 1)
        self.assertEqual(rep["duplicate_crossings_reserved"], 1)
        self.assertEqual(rep["unmatched_crossings_reserved"], 1)
        self.assertEqual(rep["reentry_reexit_reserved"], 1)

    def test_build_window_netlist_missing_used_port_fails(self):
        block = {
            "modules": {
                "compute_kernel_top": {
                    "ports": {"clk": {"direction": "input", "bits": [2]}, "rst_n": {"direction": "input", "bits": [3]}},
                    "cells": {"u_ff": {"type": "FDRE", "connections": {"C": [2], "R": [3]}}},
                }
            }
        }
        harness = {
            "modules": {
                "ypcb_pcie_x8_dual_ddr3_socket_top": {
                    "netnames": {"comp_clk": {"bits": [10]}, "kd_rst_n": {"bits": [11]}},
                    "cells": {"u_compute_zone.u_ff": {"type": "FDRE", "connections": {"C": [10], "R": [11]}}},
                }
            }
        }
        window_map = {"wires": {"T/CLK": "N_CLK"}, "nodes": {"N_CLK": {"in": "X0Y0/PIN.CLK", "out": "X0Y0/POUT.CLK"}}}
        with self.assertRaises(ValueError):
            gpb.build_window_netlist(block, harness, ["comp_clk\tin\tT/CLK"], window_map)

    def test_build_window_netlist_same_node_reentry_not_reserved(self):
        block = {
            "modules": {
                "compute_kernel_top": {
                    "ports": {"clk": {"direction": "input", "bits": [2]}},
                    "cells": {"u_ff": {"type": "FDRE", "connections": {"C": [2]}}},
                }
            }
        }
        harness = {
            "modules": {
                "ypcb_pcie_x8_dual_ddr3_socket_top": {
                    "netnames": {"comp_clk": {"bits": [10]}},
                    "cells": {"u_compute_zone.u_ff": {"type": "FDRE", "connections": {"C": [10]}}},
                }
            }
        }
        window_map = {"wires": {"T/CLK": "N_CLK"}, "nodes": {"N_CLK": {"in": "X0Y0/PIN.CLK", "out": "X0Y0/POUT.CLK"}}}
        _nl, reserve, _rep = gpb.build_window_netlist(
            block, harness, ["comp_clk\tin\tT/CLK", "comp_clk\treentry\tT/CLK"], window_map
        )
        self.assertEqual(reserve, [])

    def test_build_window_netlist_const_output_ports_pinned(self):
        block = {
            "modules": {
                "compute_kernel_top": {
                    "ports": {
                        "clk": {"direction": "input", "bits": [2]},
                        "o_m0_req_we": {"direction": "output", "bits": ["0"]},
                        "o_m0_rd_ready": {"direction": "output", "bits": ["1"]},
                        "o_m1_req_we": {"direction": "output", "bits": ["0"]},
                    },
                    "cells": {"u_ff": {"type": "FDRE", "connections": {"C": [2]}}},
                }
            }
        }
        harness = {
            "modules": {
                "ypcb_pcie_x8_dual_ddr3_socket_top": {
                    "netnames": {
                        "comp_clk": {"bits": [10]},
                        "kd_m0_req_we": {"bits": [11]},
                        "kd_m0_rd_ready": {"bits": [12]},
                        "kd_m1_req_we": {"bits": [13]},
                    },
                    "cells": {
                        "u_compute_zone.u_ff": {
                            "type": "FDRE",
                            "connections": {"C": [10]},
                        }
                    },
                }
            }
        }
        window_map = {
            "wires": {
                "T/CLK": "N_CLK",
                "T/WE": "N_WE",
                "T/RDY": "N_RDY",
            },
            "nodes": {
                "N_CLK": {"in": "X0Y0/PIN.CLK", "out": "X0Y0/POUT.CLK"},
                "N_WE": {"in": "X0Y0/PIN.WE", "out": "X0Y0/POUT.WE"},
                "N_RDY": {"in": "X0Y0/PIN.RDY", "out": "X0Y0/POUT.RDY"},
            },
        }
        iface = [
            "comp_clk\tin\tT/CLK",
            "kd_m0_req_we\tout\tT/WE",
            "kd_m0_rd_ready\tout\tT/RDY",
        ]
        out_nl, reserve, rep = gpb.build_window_netlist(block, harness, iface, window_map)
        cells = out_nl["modules"]["compute_kernel_top"]["cells"]
        self.assertEqual(cells["partpin_out_o_m0_req_we_0"]["type"], "PARTPIN_OUT")
        self.assertEqual(cells["partpin_out_o_m0_req_we_0"]["connections"], {"I": ["0"]})
        self.assertEqual(cells["partpin_out_o_m0_req_we_0"]["attributes"]["BEL"], "X0Y0/POUT.WE")
        self.assertEqual(cells["partpin_out_o_m0_rd_ready_0"]["type"], "PARTPIN_OUT")
        self.assertEqual(cells["partpin_out_o_m0_rd_ready_0"]["connections"], {"I": ["1"]})
        self.assertEqual(cells["partpin_out_o_m0_rd_ready_0"]["attributes"]["BEL"], "X0Y0/POUT.RDY")
        self.assertNotIn("partpin_out_o_m1_req_we_0", cells)
        self.assertEqual(reserve, [])
        self.assertEqual(rep["const_output_bits_pinned"], 2)
        self.assertEqual(rep["used_port_bits_pinned"], 3)
        self.assertEqual(rep["unused_port_bits_skipped"], 1)


    def test_build_window_netlist_multi_out_crossings_all_pinned(self):
        block = {
            "modules": {
                "compute_kernel_top": {
                    "ports": {
                        "clk": {"direction": "input", "bits": [2]},
                        "o_req_valid": {"direction": "output", "bits": [3]},
                    },
                    "cells": {"u_ff": {"type": "FDRE", "connections": {"C": [2], "Q": [3]}}},
                }
            }
        }
        harness = {
            "modules": {
                "ypcb_pcie_x8_dual_ddr3_socket_top": {
                    "netnames": {"comp_clk": {"bits": [10]}, "kd_req_valid": {"bits": [11]}},
                    "cells": {"u_compute_zone.u_ff": {"type": "FDRE", "connections": {"C": [10], "Q": [11]}}},
                }
            }
        }
        window_map = {
            "wires": {
                "T/CLK": "N_CLK",
                "T/OV0": "N_OV0",
                "T/OV0_ALIAS": "N_OV0",
                "T/OV1": "N_OV1",
                "T/OV2": "N_OV2",
            },
            "nodes": {
                "N_CLK": {"in": "X0Y0/PIN.CLK", "out": "X0Y0/POUT.CLK"},
                "N_OV0": {"in": "X0Y0/PIN.OV0", "out": "X0Y0/POUT.OV0"},
                "N_OV1": {"in": "X0Y0/PIN.OV1", "out": "X0Y0/POUT.OV1"},
                "N_OV2": {"in": "X0Y0/PIN.OV2", "out": "X0Y0/POUT.OV2"},
            },
        }
        iface = [
            "comp_clk	in	T/CLK",
            "kd_req_valid	out	T/OV0",
            "kd_req_valid	out	T/OV0_ALIAS",
            "kd_req_valid	out	T/OV1",
            "kd_req_valid	out	T/OV2",
        ]
        out_nl, reserve, rep = gpb.build_window_netlist(block, harness, iface, window_map)
        cells = out_nl["modules"]["compute_kernel_top"]["cells"]
        self.assertEqual(cells["partpin_out_o_req_valid_0"]["attributes"]["BEL"], "X0Y0/POUT.OV0")
        self.assertEqual(cells["partpin_out_o_req_valid_0_1"]["attributes"]["BEL"], "X0Y0/POUT.OV1")
        self.assertEqual(cells["partpin_out_o_req_valid_0_2"]["attributes"]["BEL"], "X0Y0/POUT.OV2")
        self.assertEqual(cells["partpin_out_o_req_valid_0_1"]["connections"], {"I": [3]})
        self.assertEqual(reserve, [])
        self.assertEqual(rep["extra_output_crossings_pinned"], 2)
        self.assertEqual(rep["output_reexit_pinned"], 0)
        self.assertEqual(rep["duplicate_crossings_reserved"], 0)

    def test_build_window_netlist_output_out_reentry_reexit(self):
        block = {
            "modules": {
                "compute_kernel_top": {
                    "ports": {
                        "clk": {"direction": "input", "bits": [2]},
                        "o_wdata": {"direction": "output", "bits": [3]},
                        "o_const": {"direction": "output", "bits": ["0"]},
                    },
                    "cells": {"u_ff": {"type": "FDRE", "connections": {"C": [2], "Q": [3]}}},
                }
            }
        }
        harness = {
            "modules": {
                "ypcb_pcie_x8_dual_ddr3_socket_top": {
                    "netnames": {
                        "comp_clk": {"bits": [10]},
                        "kd_wdata": {"bits": [11]},
                        "kd_const": {"bits": [12]},
                    },
                    "cells": {"u_compute_zone.u_ff": {"type": "FDRE", "connections": {"C": [10], "Q": [11]}}},
                }
            }
        }
        window_map = {
            "wires": {
                "T/CLK": "N_CLK",
                "T/WD_OUT": "N_WD_OUT",
                "T/WD_RE": "N_WD_RE",
                "T/WD_RX": "N_WD_RX",
                "T/CO_OUT": "N_CO_OUT",
                "T/CO_RX": "N_CO_RX",
            },
            "nodes": {
                "N_CLK": {"in": "X0Y0/PIN.CLK", "out": "X0Y0/POUT.CLK"},
                "N_WD_OUT": {"in": "X0Y0/PIN.WD_OUT", "out": "X0Y0/POUT.WD_OUT"},
                "N_WD_RE": {"in": "X0Y0/PIN.WD_RE", "out": "X0Y0/POUT.WD_RE"},
                "N_WD_RX": {"in": "X0Y0/PIN.WD_RX", "out": "X0Y0/POUT.WD_RX"},
                "N_CO_OUT": {"in": "X0Y0/PIN.CO_OUT", "out": "X0Y0/POUT.CO_OUT"},
                "N_CO_RX": {"in": "X0Y0/PIN.CO_RX", "out": "X0Y0/POUT.CO_RX"},
            },
        }
        iface = [
            "comp_clk	in	T/CLK",
            "kd_wdata	reexit	T/WD_RX",
            "kd_wdata	out	T/WD_OUT",
            "kd_wdata	reentry	T/WD_RE",
            "kd_const	out	T/CO_OUT",
            "kd_const	reexit	T/CO_RX",
        ]
        out_nl, reserve, rep = gpb.build_window_netlist(block, harness, iface, window_map)
        cells = out_nl["modules"]["compute_kernel_top"]["cells"]
        # 'out' must be pinned at k=0 and 'reexit' at k=1
        self.assertEqual(cells["partpin_out_o_wdata_0"]["attributes"]["BEL"], "X0Y0/POUT.WD_OUT")
        self.assertEqual(cells["partpin_out_o_wdata_0_1"]["attributes"]["BEL"], "X0Y0/POUT.WD_RX")
        self.assertEqual(cells["partpin_out_o_const_0"]["attributes"]["BEL"], "X0Y0/POUT.CO_OUT")
        self.assertEqual(cells["partpin_out_o_const_0_1"]["attributes"]["BEL"], "X0Y0/POUT.CO_RX")
        self.assertEqual(cells["partpin_out_o_const_0_1"]["connections"], {"I": ["0"]})
        self.assertEqual(reserve, ["X0Y0/PIN.WD_RE"])
        self.assertEqual(rep["extra_output_crossings_pinned"], 2)
        self.assertEqual(rep["output_reexit_pinned"], 2)
        self.assertEqual(rep["reentry_reexit_reserved"], 1)
        self.assertEqual(rep["iface_lines_total"], 6)

    def test_build_window_netlist_input_in_reexit_reentry(self):
        block = {
            "modules": {
                "compute_kernel_top": {
                    "ports": {
                        "clk": {"direction": "input", "bits": [2]},
                        "i_rdata": {"direction": "input", "bits": [3]},
                    },
                    "cells": {"u_ff": {"type": "FDRE", "connections": {"C": [2], "D": [3]}}},
                }
            }
        }
        harness = {
            "modules": {
                "ypcb_pcie_x8_dual_ddr3_socket_top": {
                    "netnames": {"comp_clk": {"bits": [10]}, "kd_rdata": {"bits": [11]}},
                    "cells": {"u_compute_zone.u_ff": {"type": "FDRE", "connections": {"C": [10], "D": [11]}}},
                }
            }
        }
        window_map = {
            "wires": {
                "T/CLK": "N_CLK",
                "T/RD_IN": "N_RD_IN",
                "T/RD_RX": "N_RD_RX",
                "T/RD_RE": "N_RD_RE",
            },
            "nodes": {
                "N_CLK": {"in": "X0Y0/PIN.CLK", "out": "X0Y0/POUT.CLK"},
                "N_RD_IN": {"in": "X0Y0/PIN.RD_IN", "out": "X0Y0/POUT.RD_IN"},
                "N_RD_RX": {"in": "X0Y0/PIN.RD_RX", "out": "X0Y0/POUT.RD_RX"},
                "N_RD_RE": {"in": "X0Y0/PIN.RD_RE", "out": "X0Y0/POUT.RD_RE"},
            },
        }
        iface = [
            "comp_clk	in	T/CLK",
            "kd_rdata	in	T/RD_IN",
            "kd_rdata	reexit	T/RD_RX",
            "kd_rdata	reentry	T/RD_RE",
        ]
        out_nl, reserve, rep = gpb.build_window_netlist(block, harness, iface, window_map)
        cells = out_nl["modules"]["compute_kernel_top"]["cells"]
        self.assertEqual(cells["partpin_in_i_rdata_0"]["attributes"]["BEL"], "X0Y0/PIN.RD_IN")
        self.assertNotIn("partpin_out_i_rdata_0", cells)
        self.assertEqual(set(reserve), {"X0Y0/PIN.RD_RX", "X0Y0/PIN.RD_RE"})
        self.assertEqual(rep["output_reexit_pinned"], 0)
        self.assertEqual(rep["reentry_reexit_reserved"], 2)
        self.assertEqual(rep["iface_lines_total"], 4)


    def test_merge_fasm_enable_buffer_track_enforcement(self):
        harness = [
            "CLBLL_L_X10Y10.A.LUT.INIT = 64'h0",
            "CLBLL_L_X10Y10.B.LUT.INIT = 64'h1",
            "HCLK_R_X10Y25.ENABLE_BUFFER.HCLK_CK_BUFHCLK2",
        ]
        win_ok = [
            "CLBLL_L_X10Y10.C.LUT.INIT = 64'h2",
            "HCLK_R_X10Y25.ENABLE_BUFFER.HCLK_CK_BUFHCLK0",
        ]
        merged, stats = gpb.merge_fasm_text(
            harness, win_ok, {"CLBLL_L_X10Y10", "HCLK_R_X10Y25"}, comp_clk_tracks={0}
        )
        self.assertIn("HCLK_R_X10Y25.ENABLE_BUFFER.HCLK_CK_BUFHCLK0", merged)
        self.assertIn("HCLK_R_X10Y25.ENABLE_BUFFER.HCLK_CK_BUFHCLK2", merged)
        self.assertEqual(stats["window_hclk_leaves_added"], 1)

        win_bad_track = ["HCLK_R_X10Y25.ENABLE_BUFFER.HCLK_CK_BUFHCLK2"]
        # Identical static HCLK feature is skipped unchanged; a NEW feature on track 2 must raise.
        win_bad_new = ["HCLK_R_X12Y25.ENABLE_BUFFER.HCLK_CK_BUFHCLK2"]
        with self.assertRaises(ValueError):
            gpb.merge_fasm_text(
                harness, win_bad_new, {"CLBLL_L_X10Y10", "HCLK_R_X10Y25", "HCLK_R_X12Y25"}, comp_clk_tracks={0}
            )
        # Sanity: identical static feature is harmlessly unchanged
        _m2, st2 = gpb.merge_fasm_text(harness, win_bad_track, {"CLBLL_L_X10Y10", "HCLK_R_X10Y25"}, comp_clk_tracks={0})
        self.assertEqual(st2["window_hclk_unchanged"], 1)

    def test_fast_window_only_matches_full_partial_bit_exact(self):
        harness = [
            "CLBLL_L_X1Y1.A.LUT.INIT = 64'hAAAA",
            "CLBLL_L_X10Y10.A.LUT.INIT = 64'h1111",
            "HCLK_R_X10Y25.ENABLE_BUFFER.HCLK_CK_BUFHCLK0",
        ]
        win = [
            "CLBLL_L_X10Y10.B.LUT.INIT = 64'h2222",
            "HCLK_R_X10Y25.HCLK_LEAF_CLK_B_TOP0.HCLK_CK_BUFHCLK0",
        ]
        win_tiles = {"CLBLL_L_X10Y10", "HCLK_R_X10Y25"}
        wo_lines, wo_stats = gpb.merge_fasm_text(harness, win, win_tiles, comp_clk_tracks={0}, window_only=True)
        self.assertEqual(wo_stats["window_only"], 1)
        self.assertEqual(wo_stats["static_kept"], 0)
        self.assertNotIn("CLBLL_L_X1Y1.A.LUT.INIT = 64'hAAAA", wo_lines)
        self.assertIn("HCLK_R_X10Y25.ENABLE_BUFFER.HCLK_CK_BUFHCLK0", wo_lines)

        cols = [{"bt": 0, "half": 1, "row": 1, "col": 10, "frames": 2}]
        static_addr = gpb.make_far(0, 1, 1, 1, 0)
        w0 = gpb.make_far(0, 1, 1, 10, 0)
        static_fr = [0x12345678] * gpb.WORDS_PER_FRAME
        win_fr = [0xDEADBEEF] * gpb.WORDS_PER_FRAME
        harness_frames = {static_addr: static_fr}
        merged_frames = {static_addr: static_fr, w0: win_fr}
        window_frames = {w0: win_fr}

        words_full, audit_full = gpb.build_partial_stream(harness_frames, merged_frames, cols)
        words_fast, audit_fast = gpb.build_partial_stream_from_window_frames(window_frames, cols)
        self.assertEqual(words_fast, words_full)
        self.assertEqual(audit_fast["total_frames"], audit_full["total_frames"])
        self.assertEqual(audit_fast["blank_zero_filled_frames"], 1)
        self.assertEqual(audit_fast["mode"], "window_frames_sparse")

        # Out-of-window non-zero frame must be rejected
        with self.assertRaises(ValueError):
            gpb.build_partial_stream_from_window_frames({w0: win_fr, static_addr: static_fr}, cols)

if __name__ == "__main__":
    unittest.main(verbosity=2)
