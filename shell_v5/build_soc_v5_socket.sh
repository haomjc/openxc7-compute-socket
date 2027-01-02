#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TOOLS="${ROOT}/tools"
GEN="${ROOT}/generated"
MODE="${1:-auto}"
SIM_IMAGE="${SIM_IMAGE:-iverilog-sim:latest}"
SYNTH_IMAGE="${SYNTH_IMAGE:-openxc7-20261227:latest}"
EXT_PCIE="${EXT_PCIE:-${ROOT}/third_party/external/pcie_7x}"
EXT_DDR3="${EXT_DDR3:-${ROOT}/third_party/external/uberddr3}"

echo "=== [1/3] Compose manifests & syntax-check generated scripts ==="
for k in anchor_v1 vec_mac_512_v1 axi4_shim_demo_v1 stream_xform_256_v1 opentpu_mxu_v1 opentpu_mxu_16x16_v1 axi4_mo_dma_512_v1; do
  python3 "${TOOLS}/compose_soc.py" "${ROOT}/kernels/${k}/kernel.json" --out-dir "${GEN}/${k}"
  python3 -m py_compile "${GEN}/${k}/pre_place_socket_gen.py"
done
for k in pr_mve_a pr_mve_b riscv_vex_v1 riscv_vex_dpr_v1 pr_ch0_xor_v1 vec_mac_ch0_dsp48_v1; do
  python3 "${TOOLS}/compose_soc.py" "${ROOT}/kernels/${k}/manifest.json" --out-dir "${GEN}/${k}"
  python3 -m py_compile "${GEN}/${k}/pre_place_socket_gen.py"
done
python3 "${ROOT}/socket_v2/tools/compose_multi_soc.py" \
  "${ROOT}/kernels/combo_3k_v2/multi_kernel.json" --out-dir "${GEN}/combo_3k_v2"
python3 -m py_compile "${GEN}/combo_3k_v2/pre_place_socket_gen.py"

echo "=== [2/3] Standalone Icarus Verilog simulations (zero external IP required) ==="
run_sim() {
  if command -v iverilog >/dev/null 2>&1 && command -v vvp >/dev/null 2>&1; then
    bash -lc "$1"
  else
    docker run --rm -v "${ROOT}:/work:ro" -v /tmp/openxc7_sock_sim:/out "${SIM_IMAGE}" bash -lc "$1"
  fi
}

mkdir -p /tmp/openxc7_sock_sim
WORK_DIR="$(command -v iverilog >/dev/null 2>&1 && echo "${ROOT}" || echo "/work")"
SIM_OUT="$(command -v iverilog >/dev/null 2>&1 && echo "/tmp/openxc7_sock_sim" || echo "/out")"

run_sim "
  set -euo pipefail
  mkdir -p '${SIM_OUT}'
  cd '${WORK_DIR}'

  echo '--- BFM 1: anchor_v1 ---'
  iverilog -g2012 -Icontract -DTEST_ANCHOR -s tb_socket_bfm -o '${SIM_OUT}/bfm_anchor.vvp' \
    contract/compute_socket_csr_cdc.v contract/compute_socket_mem_cdc.v contract/compute_socket_axis_cdc.v contract/shell_bfm.v \
    kernels/anchor_v1/compute_kernel_top.v shell_v5/sim/tb_socket_bfm.v
  vvp '${SIM_OUT}/bfm_anchor.vvp'

  echo '--- BFM 2: anchor_v1 anti-hang watchdog ---'
  iverilog -g2012 -Icontract -DTEST_ANCHOR_HANG -s tb_socket_bfm -o '${SIM_OUT}/bfm_hang.vvp' \
    contract/compute_socket_csr_cdc.v contract/compute_socket_mem_cdc.v contract/compute_socket_axis_cdc.v contract/shell_bfm.v \
    kernels/anchor_v1/compute_kernel_top.v shell_v5/sim/tb_socket_bfm.v
  vvp '${SIM_OUT}/bfm_hang.vvp'

  echo '--- BFM 3: vec_mac_512_v1 ---'
  iverilog -g2012 -Icontract -DTEST_VEC_MAC -s tb_socket_bfm -o '${SIM_OUT}/bfm_vmac.vvp' \
    contract/compute_socket_csr_cdc.v contract/compute_socket_mem_cdc.v contract/compute_socket_axis_cdc.v contract/shell_bfm.v \
    kernels/vec_mac_512_v1/compute_kernel_top.v shell_v5/sim/tb_socket_bfm.v
  vvp '${SIM_OUT}/bfm_vmac.vvp'

  echo '--- BFM 4: axi4_shim_demo_v1 ---'
  iverilog -g2012 -Icontract -DTEST_AXI4_SHIM -s tb_socket_bfm -o '${SIM_OUT}/bfm_axi.vvp' \
    contract/compute_socket_csr_cdc.v contract/compute_socket_mem_cdc.v contract/compute_socket_axis_cdc.v contract/shell_bfm.v \
    kernels/axi4_shim_demo_v1/axi4_to_native512_shim.v kernels/axi4_shim_demo_v1/compute_kernel_top.v shell_v5/sim/tb_socket_bfm.v
  vvp '${SIM_OUT}/bfm_axi.vvp'

  echo '--- BFM 5: stream_xform_256_v1 ---'
  iverilog -g2012 -Icontract -DTEST_STREAM_XFORM -s tb_socket_bfm -o '${SIM_OUT}/bfm_strm.vvp' \
    contract/compute_socket_csr_cdc.v contract/compute_socket_mem_cdc.v contract/compute_socket_axis_cdc.v contract/shell_bfm.v \
    kernels/stream_xform_256_v1/compute_kernel_top.v shell_v5/sim/tb_socket_bfm.v
  vvp '${SIM_OUT}/bfm_strm.vvp'

  echo '--- Full-SoC Integration: joint_soc_csr + Hsiao ECC + vec_mac_512_v1 ---'
  iverilog -g2012 -Icontract -s tb_soc_v5_socket -o '${SIM_OUT}/soc_v5.vvp' \
    contract/compute_socket_csr_cdc.v contract/compute_socket_mem_cdc.v \
    kernels/vec_mac_512_v1/compute_kernel_top.v \
    shell_v5/rtl/hsiao_ecc_72_64.v shell_v5/rtl/ddr3_ch_ecc_subsystem.v shell_v5/rtl/joint_soc_csr.v \
    shell_v5/sim/tb_soc_v5_socket.v
  vvp '${SIM_OUT}/soc_v5.vvp'

  echo '--- Full-SoC DMA Stream Bypass: pcie_7s_bm_dma_128 + AXIS-256 CDC + stream_xform_256_v1 ---'
  iverilog -g2012 -Icontract -s tb_dma_stream_bypass -o '${SIM_OUT}/dma_strm_byp.vvp' \
    contract/compute_socket_csr_cdc.v contract/compute_socket_mem_cdc.v contract/compute_socket_axis_cdc.v \
    shell_v5/rtl/pcie_7s_bm_dma_128.v kernels/stream_xform_256_v1/compute_kernel_top.v \
    shell_v5/sim/tb_dma_stream_bypass.v
  vvp '${SIM_OUT}/dma_strm_byp.vvp'

  echo '--- Full-SoC DMA Stream Bypass: opentpu_mxu_v1 (4x8 INT8 systolic) ---'
  iverilog -g2012 -Icontract -Ithird_party/opentpu -s tb_opentpu_mxu -o '${SIM_OUT}/opentpu_mxu.vvp' \
    contract/compute_socket_csr_cdc.v contract/compute_socket_mem_cdc.v contract/compute_socket_axis_cdc.v \
    shell_v5/rtl/pcie_7s_bm_dma_128.v third_party/opentpu/otpu_tech_dsp_generic.sv \
    kernels/opentpu_mxu_v1/compute_kernel_top.v shell_v5/sim/tb_opentpu_mxu.v
  vvp '${SIM_OUT}/opentpu_mxu.vvp'

  echo '--- Full-SoC DMA Stream Bypass: opentpu_mxu_16x16_v1 (16x16 INT8 systolic, 256 DSP) ---'
  iverilog -g2012 -Icontract -Ithird_party/opentpu -s tb_opentpu_mxu_16x16 -o '${SIM_OUT}/opentpu_mxu_16x16.vvp' \
    contract/compute_socket_csr_cdc.v contract/compute_socket_mem_cdc.v contract/compute_socket_axis_cdc.v \
    shell_v5/rtl/pcie_7s_bm_dma_128.v third_party/opentpu/otpu_tech_dsp_generic.sv \
    kernels/opentpu_mxu_16x16_v1/compute_kernel_top.v shell_v5/sim/tb_opentpu_mxu_16x16.v
  vvp '${SIM_OUT}/opentpu_mxu_16x16.vvp'

  echo '--- 32-Entry DMA Descriptor Queue + Optional MSI ---'
  iverilog -g2012 -Icontract -s tb_dma_desc_queue -o '${SIM_OUT}/dma_desc_queue.vvp' \
    shell_v5/rtl/dma_desc_queue.v shell_v5/rtl/pcie_7s_bm_dma_128.v shell_v5/sim/tb_dma_desc_queue.v
  vvp '${SIM_OUT}/dma_desc_queue.vvp'

  echo '--- External PCIe Split-CplD 16-tag x 512B MRd + MPS=128B Fallback (8 tests) ---'
  iverilog -g2012 -Icontract -s tb_pcie_dma_ext_cpld -o '${SIM_OUT}/pcie_dma_ext_cpld.vvp' \
    shell_v5/rtl/axis128_250_to_256_125_bridge.v shell_v5/rtl/pcie_7s_bm_dma_128.v shell_v5/sim/tb_pcie_dma_ext_cpld.v
  vvp '${SIM_OUT}/pcie_dma_ext_cpld.vvp'

  echo '--- Socket v2 Memory Arbiter ---'
  iverilog -g2012 -Isocket_v2/rtl -s tb_socket_v2_mem_arb -o '${SIM_OUT}/v2_mem_arb.vvp' \
    socket_v2/rtl/socket_v2_mem_arb.v socket_v2/sim/tb_socket_v2_mem_arb.v
  vvp '${SIM_OUT}/v2_mem_arb.vvp'

  echo '--- Socket v2 3-Kernel Combo (combo_3k_v2) ---'
  iverilog -g2012 -Icontract -Isocket_v2/rtl -Ithird_party/opentpu -s tb_socket_v2_combo -o '${SIM_OUT}/v2_combo.vvp' \
    contract/compute_socket_csr_cdc.v contract/compute_socket_mem_cdc.v contract/compute_socket_axis_cdc.v \
    socket_v2/rtl/socket_v2_mem_arb.v socket_v2/rtl/socket_v2_axis_xbar.v \
    third_party/opentpu/otpu_tech_dsp_generic.sv \
    generated/combo_3k_v2/slot_0_vec_mac_512_v1.v \
    generated/combo_3k_v2/slot_1_stream_xform_256_v1.v \
    generated/combo_3k_v2/slot_2_opentpu_mxu_v1.v \
    generated/combo_3k_v2/compute_kernel_top.v \
    socket_v2/sim/tb_socket_v2_combo.v
  vvp '${SIM_OUT}/v2_combo.vvp'

  echo '--- Reusable Multi-Outstanding AXI4-512 <-> Native-512 Bridge ---'
  iverilog -g2012 -Icontract -s tb_axi4_512_mo_bridge -o '${SIM_OUT}/axi4_mo_brg.vvp' \
    contract/axi4_512_mo_bridge.v shell_v5/sim/tb_axi4_512_mo_bridge.v
  vvp '${SIM_OUT}/axi4_mo_brg.vvp'

  echo '--- PCIe Device Control Restore ---'
  iverilog -g2012 -Wall -s tb_pcie_cfg_dcmd_restore -o '${SIM_OUT}/pcie_cfg_dcmd_restore.vvp' \
    shell_v5/rtl/pcie_cfg_dcmd_restore.v shell_v5/sim/tb_pcie_cfg_dcmd_restore.v
  vvp '${SIM_OUT}/pcie_cfg_dcmd_restore.vvp'

  echo '--- ICAPE2 DPR Controller & Hardware Firewall ---'
  iverilog -g2012 -Wall -s tb_icap_dpr_ctrl -o '${SIM_OUT}/icap_dpr_ctrl.vvp' \
    shell_v5/rtl/icap_dpr_ctrl.v shell_v5/sim/tb_icap_dpr_ctrl.v
  vvp '${SIM_OUT}/icap_dpr_ctrl.vvp'

  echo '--- PR Boundary Decoupler ---'
  iverilog -g2012 -Wall -s tb_pr_decoupler -o '${SIM_OUT}/pr_decoupler.vvp' \
    contract/pr_decoupler.v shell_v5/sim/tb_pr_decoupler.v
  vvp '${SIM_OUT}/pr_decoupler.vvp'

  echo '--- Wishbone-32 <-> Native-512 RMW Bridge ---'
  iverilog -g2012 -Wall -s tb_wb32_to_native512_rmw_bridge -o '${SIM_OUT}/wb32_rmw.vvp' \
    contract/wb32_to_native512_rmw_bridge.v shell_v5/sim/tb_wb32_to_native512_rmw_bridge.v
  vvp '${SIM_OUT}/wb32_rmw.vvp'

  echo '--- RV32IM VexRiscv_Full Compute Socket Kernel (riscv_vex_v1) ---'
  iverilog -g2012 -Icontract -s tb_riscv_vex_v1 -o '${SIM_OUT}/riscv_vex_v1.vvp' \
    contract/compute_socket_csr_cdc.v contract/compute_socket_mem_cdc.v contract/compute_socket_axis_cdc.v \
    contract/shell_bfm.v contract/wb32_to_native512_rmw_bridge.v \
    kernels/riscv_vex_v1/VexRiscv_Full.v kernels/riscv_vex_v1/riscv_bar0_console_clint.v \
    kernels/riscv_vex_v1/compute_kernel_top.v shell_v5/sim/tb_riscv_vex_v1.v
  vvp '${SIM_OUT}/riscv_vex_v1.vvp'

  echo '--- Large-Window DPR Partner Kernel (pr_ch0_xor_v1) ---'
  iverilog -g2012 -Icontract -s tb_pr_ch0_xor_v1 -o '${SIM_OUT}/pr_ch0_xor_v1.vvp' \
    contract/compute_socket_csr_cdc.v contract/compute_socket_mem_cdc.v contract/compute_socket_axis_cdc.v \
    contract/shell_bfm.v kernels/pr_ch0_xor_v1/compute_kernel_top.v shell_v5/sim/tb_pr_ch0_xor_v1.v
  vvp '${SIM_OUT}/pr_ch0_xor_v1.vvp'

  echo '--- Large-Window DPR 48-DSP48E1 Vector MAC (vec_mac_ch0_dsp48_v1) ---'
  iverilog -g2012 -Icontract -s tb_vec_mac_ch0_dsp48_v1 -o '${SIM_OUT}/vec_mac_ch0_dsp48_v1.vvp' \
    contract/compute_socket_csr_cdc.v contract/compute_socket_mem_cdc.v contract/compute_socket_axis_cdc.v \
    contract/shell_bfm.v kernels/vec_mac_ch0_dsp48_v1/compute_kernel_top.v shell_v5/sim/tb_vec_mac_ch0_dsp48_v1.v
  vvp '${SIM_OUT}/vec_mac_ch0_dsp48_v1.vvp'
"

if command -v make >/dev/null 2>&1 && command -v g++ >/dev/null 2>&1; then
  echo "=== [2b/3] Verilator SV-2023 full-CDC simulation (axi4_mo_dma_512_v1) ==="
  VSIM_DIR="/tmp/openxc7_sock_vsim"
  mkdir -p "${VSIM_DIR}"
  if command -v verilator >/dev/null 2>&1; then
    VROOT="$(verilator -V | awk '/VERILATOR_ROOT/ {print $NF; exit}')"
    verilator --cc --exe --main --timing --Wno-WIDTH --Wno-LATCH --Wno-UNUSED --Wno-UNOPTFLAT --Wno-DECLFILENAME --Wno-BLKSEQ --Wno-MULTIDRIVEN --Wno-MODDUP --Wno-COMBDLY -Wno-fatal \
      --Mdir "${VSIM_DIR}/vobj_axi4_mo" -I"${ROOT}/contract" -I"${ROOT}/kernels/axi4_mo_dma_512_v1" --top-module tb_axi4_mo_dma_512 \
      "${ROOT}/contract/compute_socket_csr_cdc.v" "${ROOT}/contract/compute_socket_mem_cdc.v" "${ROOT}/contract/axi4_512_mo_bridge.v" \
      "${ROOT}/kernels/axi4_mo_dma_512_v1/axi4_512_pkg.sv" "${ROOT}/kernels/axi4_mo_dma_512_v1/axi4_mo_stream_engine.sv" "${ROOT}/kernels/axi4_mo_dma_512_v1/compute_kernel_top.sv" \
      "${ROOT}/shell_v5/sim/tb_axi4_mo_dma_512.sv"
    make -C "${VSIM_DIR}/vobj_axi4_mo" VERILATOR_ROOT="${VROOT}" -f Vtb_axi4_mo_dma_512.mk -j"$(nproc)"
    "${VSIM_DIR}/vobj_axi4_mo/Vtb_axi4_mo_dma_512"
  else
    docker run --rm -u "$(id -u):$(id -g)" -v "${ROOT}:/work:ro" -v "${VSIM_DIR}:/out" "${SIM_IMAGE}" bash -lc '
      set -euo pipefail
      cd /work
      rm -rf /out/vobj_axi4_mo /out/vroot
      mkdir -p /out/vroot
      cp -r /opt/oss-cad-suite/share/verilator/include /out/vroot/include
      cp -r /opt/oss-cad-suite/share/verilator/bin /out/vroot/bin 2>/dev/null || true
      verilator --cc --exe --main --timing --Wno-WIDTH --Wno-LATCH --Wno-UNUSED --Wno-UNOPTFLAT --Wno-DECLFILENAME --Wno-BLKSEQ --Wno-MULTIDRIVEN --Wno-MODDUP --Wno-COMBDLY -Wno-fatal \
        --Mdir /out/vobj_axi4_mo -Icontract -Ikernels/axi4_mo_dma_512_v1 --top-module tb_axi4_mo_dma_512 \
        contract/compute_socket_csr_cdc.v contract/compute_socket_mem_cdc.v contract/axi4_512_mo_bridge.v \
        kernels/axi4_mo_dma_512_v1/axi4_512_pkg.sv kernels/axi4_mo_dma_512_v1/axi4_mo_stream_engine.sv kernels/axi4_mo_dma_512_v1/compute_kernel_top.sv \
        shell_v5/sim/tb_axi4_mo_dma_512.sv
    '
    make -C "${VSIM_DIR}/vobj_axi4_mo" VERILATOR_ROOT="${VSIM_DIR}/vroot" -f Vtb_axi4_mo_dma_512.mk -j"$(nproc)"
    "${VSIM_DIR}/vobj_axi4_mo/Vtb_axi4_mo_dma_512"
  fi
fi

if [ "${MODE}" = "--sim-only" ]; then
  echo "SIM_ONLY_COMPLETE"
  exit 0
fi

if [ ! -d "${EXT_PCIE}/src" ] || [ ! -d "${EXT_DDR3}/rtl" ]; then
  echo "INFO: External IP not fetched in third_party/external/. Skipping full XC7K480T synthesis."
  echo "      Run ./third_party/fetch_external_ip.sh first to build full PCIe + DDR3 bitstreams."
  exit 0
fi

echo "=== [3/3] Full XC7K480T Yosys synthesis (combo_3k_v2) ==="
docker run --rm -v "${ROOT}:/work" "${SYNTH_IMAGE}" bash -lc '
  set -euo pipefail
  cd /work
  mkdir -p build_audit
  EXT_PCIE=third_party/external/pcie_7x/src
  EXT_DDR3=third_party/external/uberddr3/rtl
  SHELL_SRCS="shell_v5/rtl/ypcb_pcie_x8_dual_ddr3_socket_top.v shell_v5/rtl/axis128_250_to_256_125_bridge.v shell_v5/rtl/dma_desc_queue.v shell_v5/rtl/pcie_7s_bm_dma_128.v shell_v5/rtl/ddr3_ch_wrappers.v shell_v5/rtl/clk_wiz.v ${EXT_DDR3}/ddr3_top.v ${EXT_DDR3}/ddr3_controller.v ${EXT_DDR3}/ddr3_phy.v shell_v5/rtl/hsiao_ecc_72_64.v shell_v5/rtl/ddr3_ch_ecc_subsystem.v shell_v5/rtl/joint_soc_csr.v shell_v5/rtl/pcie_smbus_controller.v shell_v5/rtl/bpi_nor_writer.v shell_v5/rtl/icap_dpr_ctrl.v shell_v5/rtl/pcie_cfg_dcmd_restore.v shell_v5/rtl/lm73_i2c_poller.v shell_v5/rtl/diff_clk_freq_meter.v shell_v5/rtl/jtag_bscan_axil_bridge.v shell_v5/rtl/axis128_pcie_to_csr.v ${EXT_PCIE}/pcie_axi_rx.v ${EXT_PCIE}/pcie_axi_tx.v ${EXT_PCIE}/pcie_tx_thrtl_ctl.v ${EXT_PCIE}/pcie_brams.v ${EXT_PCIE}/pcie_block_x8.v ${EXT_PCIE}/pipe_wrapper_gtx_x8.v ${EXT_PCIE}/xilinx_pcie_mmcm.v ${EXT_PCIE}/pcie_7x_x8.v contract/compute_socket_csr_cdc.v contract/compute_socket_mem_cdc.v contract/compute_socket_axis_cdc.v contract/pr_decoupler.v"
  KSRCS=$(python3 -c "import json; print(' '.join(json.load(open('generated/combo_3k_v2/filelist_synth.json'))))")
  yosys -p "read_verilog -sv -Icontract -Isocket_v2/rtl -Ithird_party/opentpu -Igenerated/combo_3k_v2 ${SHELL_SRCS} ${KSRCS}; synth_xilinx -flatten -abc9 -noiopad -noclkbuf -run begin:finalize -arch xc7 -nosrl -top ypcb_pcie_x8_dual_ddr3_socket_top; setattr -mod -unset keep_hierarchy *; setattr -unset keep_hierarchy */c:*; flatten; clean; iopadmap -bits -outpad OBUF I:O -inpad IBUF O:I -toutpad OBUFT ~T:I:O -tinoutpad IOBUF ~T:O:I:IO A:top; techmap -map +/techmap.v -map +/xilinx/cells_map.v; clkbufmap -buf BUFG O:I; clean; hierarchy -check; stat -tech xilinx; check -noinit; blackbox =A:whitebox; write_json build_audit/top_combo_3k_v2.json" > build_audit/synth_combo_3k_v2.log 2>&1
  echo "FULL_SYNTH_DONE: build_audit/top_combo_3k_v2.json"
'
