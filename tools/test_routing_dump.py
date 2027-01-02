#!/usr/bin/env python3
"""Unit tests for tools/routing_dump.py (stdlib unittest; no pytest required)."""
from __future__ import annotations

import json
from pathlib import Path
import sys
import unittest

THIS_DIR = Path(__file__).resolve().parent
REPO_ROOT = THIS_DIR.parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

import routing_dump as rd  # noqa: E402


def _synthetic_routed_json() -> dict:
    return {
        "modules": {
            "top": {
                "cells": {
                    "u_static_ff": {
                        "type": "FDRE",
                        "attributes": {"NEXTPNR_BEL": "SLICE_X10Y20/AFF"},
                        "port_directions": {"D": "input", "Q": "output"},
                        "connections": {"D": [2], "Q": [5]},
                    },
                    "net_a$holdbuf0": {
                        "type": "SLICE_LUTX",
                        "attributes": {"NEXTPNR_BEL": "SLICE_X10Y21/A6LUT", "X_ORIG_TYPE": "LUT1"},
                        "port_directions": {"A1": "input", "O6": "output"},
                        "connections": {"A1": [1], "O6": [2]},
                    },
                    "net_a$holdbuf1": {
                        "type": "SLICE_LUTX",
                        "attributes": {"NEXTPNR_BEL": "SLICE_X10Y22/B6LUT", "X_ORIG_TYPE": "LUT1"},
                        "port_directions": {"A1": "input", "O6": "output"},
                        "connections": {"A1": [2], "O6": [4]},
                    },
                    "u_sink_2": {
                        "type": "FDRE",
                        "attributes": {"NEXTPNR_BEL": "SLICE_X10Y23/CFF"},
                        "port_directions": {"D": "input"},
                        "connections": {"D": [4]},
                    },
                    "u_compute_zone.ff0": {
                        "type": "FDRE",
                        "attributes": {"NEXTPNR_BEL": "SLICE_X54Y150/AFF"},
                        "port_directions": {"D": "input", "Q": "output"},
                        "connections": {"D": [5], "Q": [6]},
                    },
                    "u_compute_zone.ff1": {
                        "type": "FDRE",
                        "attributes": {"NEXTPNR_BEL": "SLICE_X54Y151/AFF"},
                        "port_directions": {"D": "input"},
                        "connections": {"D": [6]},
                    },
                },
                "netnames": {
                    "net_a": {
                        "bits": [1],
                        "attributes": {
                            "ROUTING": "CLBLL_R_X10Y20/CLBLL_LL_A;;3;INT_R_X10Y20/EE2BEG0;INT_R_X10Y20/INT_R.EE2BEG0->>LOGIC_OUTS_R0;3"
                        },
                    },
                    "net_a$holdbuf0$net": {
                        "bits": [2],
                        "attributes": {"ROUTING": "INT_R_X10Y21/IMUX1;;3"},
                    },
                    "net_a$holdbuf1$net": {
                        "bits": [4],
                        "attributes": {"ROUTING": "INT_R_X10Y22/IMUX2;;3"},
                    },
                    "crossing_in": {
                        "bits": [5],
                        "attributes": {"ROUTING": "INT_L_X54Y150/IMUX0;;3"},
                    },
                    "u_compute_zone.internal_n": {
                        "bits": [6],
                        "attributes": {"ROUTING": "INT_L_X54Y151/IMUX0;;3"},
                    },
                    "internal_no_prefix": {
                        "bits": [6],
                        "attributes": {"ROUTING": "INT_L_X54Y151/IMUX1;;3"},
                    },
                },
            }
        }
    }


class TestRoutingDump(unittest.TestCase):
    def test_extraction_and_exclude_prefix(self):
        pre, route, hbufs, stats = rd.dump_routing(
            _synthetic_routed_json(),
            exclude_prefixes=("u_compute_zone.",),
        )
        # Preplaced excludes u_compute_zone.*
        self.assertEqual(len(pre), 4)
        self.assertIn("u_static_ff\tSLICE_X10Y20/AFF", pre)
        self.assertIn("net_a$holdbuf0\tSLICE_X10Y21/A6LUT", pre)
        self.assertFalse(any(line.startswith("u_compute_zone.") for line in pre))

        # Prerouted keeps static + crossing net, drops prefixed and purely internal excluded nets
        self.assertTrue(any(line.startswith("net_a\t") for line in route))
        self.assertTrue(any(line.startswith("crossing_in\t") for line in route))
        self.assertFalse(any(line.startswith("u_compute_zone.internal_n\t") for line in route))
        self.assertFalse(any(line.startswith("internal_no_prefix\t") for line in route))

        # Holdbufs emits exact 5-column TSV matching xilinx.cc:apply_holdbufs()
        self.assertIn("net_a$holdbuf0\tnet_a\tnet_a$holdbuf0$net\tnet_a$holdbuf1\tA1", hbufs)
        self.assertIn("net_a$holdbuf0\tnet_a\tnet_a$holdbuf0$net\tu_static_ff\tD", hbufs)
        self.assertIn("net_a$holdbuf1\tnet_a$holdbuf0$net\tnet_a$holdbuf1$net\tu_sink_2\tD", hbufs)
        self.assertEqual(stats["holdbuf_cells"], 2)
        self.assertEqual(stats["holdbuf_records"], 3)

    def test_malformed_routing_raises(self):
        bad = {
            "modules": {
                "top": {
                    "cells": {},
                    "netnames": {"n": {"bits": [1], "attributes": {"ROUTING": "wire_only;pip_only"}}},
                }
            }
        }
        with self.assertRaises(ValueError):
            rd.dump_routing(bad)

    def test_smoke_parse_existing_build_json(self):
        candidates = sorted((REPO_ROOT / "build_pnr").glob("*/top_socket.json"))
        if not candidates:
            self.skipTest("No build_pnr/*/top_socket.json available")
        jdata = json.loads(candidates[0].read_text(encoding="utf-8"))
        pre, route, hbufs, stats = rd.dump_routing(jdata, exclude_prefixes=("u_compute_zone.",))
        self.assertGreater(stats["total_cells"], 0)
        self.assertIsInstance(pre, list)
        self.assertIsInstance(route, list)
        self.assertIsInstance(hbufs, list)


if __name__ == "__main__":
    unittest.main(verbosity=2)
