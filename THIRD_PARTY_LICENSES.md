# Third-Party Licenses & External Dependencies

All original files in this repository (`contract/`, `socket_v2/`, `tools/`, `host/`, `boards/`, `shell_v5/` glue RTL & scripts, and MIT-licensed reference kernels) are released under the **MIT License** (see [`LICENSE`](LICENSE)).

## Bundled Third-Party Files

| Path | Upstream Project | License | Notes |
| --- | --- | --- | --- |
| `third_party/opentpu/` | [`FeSens/openTPU`](https://github.com/FeSens/openTPU) | **Apache-2.0** | `otpu_tech_dsp_generic.sv`, `otpu_tech_dsp_xilinx7.sv`, verbatim `LICENSE` and `NOTICE` included. Used by `kernels/opentpu_mxu_v1/`. |
| `kernels/riscv_vex_v1/VexRiscv_Full.v` | [`SpinalHDL/VexRiscv`](https://github.com/SpinalHDL/VexRiscv) (`8542a578`, generated with SpinalHDL v1.9.4 `27001855`) | **MIT** | Generated RV32IM Wishbone CPU Verilog (`VexRiscv`), used by `kernels/riscv_vex_v1/`. |

## Optional External IP (Not Committed to This Repository)

To keep this repository purely permissive (`MIT` / `Apache-2.0`), external PCIe and DDR3 IP cores are **not** vendored here. They are fetched on demand into gitignored `third_party/external/` by [`third_party/fetch_external_ip.sh`](third_party/fetch_external_ip.sh):

| Dependency | Upstream / PR Reference | License | Impact on Combined Bitstreams |
| --- | --- | --- | --- |
| `pcie_7x` (Kintex-7 Gen2 x8 128-bit) | [`regymm/pcie_7x#6`](https://github.com/regymm/pcie_7x/pull/6) (`9d27a73b`) | **CERN-OHL-P-2.0** (contains files referencing AMD/Xilinx Vivado 2019.1 Webpack terms) | Review upstream terms before redistributing generated bitstreams. |
| `UberDDR3` (DDR3-1066 ECC PHY/controller) | [`AngeloJacobo/UberDDR3#49`](https://github.com/AngeloJacobo/UberDDR3/pull/49) (`734c82e4`), see also [`#47`](https://github.com/AngeloJacobo/UberDDR3/pull/47) (`c015f1ed`) and [`#48`](https://github.com/AngeloJacobo/UberDDR3/pull/48) (`250d7ab3`) | **GPL-3.0** | Combining `UberDDR3` into a complete SoC bitstream subjects the redistributed combined work to GPL-3.0. |
