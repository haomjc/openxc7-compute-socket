#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
KERNEL="${KERNEL:-combo_3k_v2}"
TOOLCHAIN="${TOOLCHAIN:-himbaechel}"
CHIPDB_DIR="${CHIPDB_DIR:-${ROOT}/chipdb}"
REF_XDC="${REF_XDC:-${ROOT}/boards/ypcb-00338-1p1/ypcb_00338_1p1_socket.xdc}"
GEN_DIR="${ROOT}/generated/${KERNEL}"
if [ "${TOOLCHAIN}" = "himbaechel" ]; then
  SEEDS="${SEEDS:-3}"
  PNR_IMAGE="${PNR_IMAGE:-openxc7-20261227:latest}"
  PACK_IMAGE="${PACK_IMAGE:-openxc7-20261227:latest}"
  CHIPDB_FILE="${CHIPDB_FILE:-chipdb-xc7k480tffg1156-2-20261227b.bin}"
  OUT_DIR="${OUT_DIR:-${ROOT}/build_pnr/${KERNEL}_himbaechel}"
  PRJXRAY_DB_ROOT="/prjxray-db/kintex7"
elif [ "${TOOLCHAIN}" = "legacy" ]; then
  SEEDS="${SEEDS:-3 4}"
  PNR_IMAGE="${PNR_IMAGE:-openxc7-45a986b-tuned-fp:latest}"
  PACK_IMAGE="${PACK_IMAGE:-openxc7-latest:latest}"
  CHIPDB_FILE="${CHIPDB_FILE:-xc7k480tffg1156-2.bin.bak_20260424}"
  OUT_DIR="${OUT_DIR:-${ROOT}/build_pnr/${KERNEL}}"
  PRJXRAY_DB_ROOT="/nextpnr-xilinx/xilinx/external/prjxray-db/kintex7"
else
  echo "ERROR: Unknown TOOLCHAIN=${TOOLCHAIN} (expected legacy or himbaechel)" >&2
  exit 2
fi
RAW_JSON="${RAW_JSON:-${ROOT}/build_audit/top_${KERNEL}.json}"
MIN_CTRL_MHZ="${MIN_CTRL_MHZ:-105.0}"
if [ -f "${ROOT}/kernels/${KERNEL}/multi_kernel.json" ]; then
  IS_MULTI_V2=1
  MANIFEST_JSON="${GEN_DIR}/kernel.json"
else
  IS_MULTI_V2=0
  MANIFEST_JSON="${ROOT}/kernels/${KERNEL}/kernel.json"
fi
TARGET_CLK_MHZ="$(python3 -c "import json; print(float(json.load(open('${MANIFEST_JSON}' if ${IS_MULTI_V2} == 0 else '${ROOT}/kernels/${KERNEL}/multi_kernel.json'))['target_clk_mhz']))")"

mkdir -p "${OUT_DIR}"
trap 'docker ps -aq --filter "name=^pnr_sock_s" | xargs -r docker rm -f >/dev/null 2>&1 || true' EXIT INT TERM

if [ "${IS_MULTI_V2}" = "1" ]; then
  echo "=== [0/4] Compose Socket v2 multi-kernel manifest: ${KERNEL} ==="
  python3 "${ROOT}/socket_v2/tools/compose_multi_soc.py" "${ROOT}/kernels/${KERNEL}/multi_kernel.json" --out-dir "${GEN_DIR}"
else
  echo "=== [0/4] Compose kernel manifest: ${KERNEL} ==="
  python3 "${ROOT}/tools/compose_soc.py" "${MANIFEST_JSON}" --out-dir "${GEN_DIR}"
fi
python3 -m py_compile "${GEN_DIR}/pre_place_socket_gen.py"

if [ ! -s "${RAW_JSON}" ]; then
  echo "ERROR: ${RAW_JSON} missing; run build_soc_v5_socket.sh first (or add Yosys fallback)."
  exit 1
fi

echo "=== [1/4] Stage 1c: XDC validation + netlist audit + LUT dedup + phys_opt + create_clock ==="
python3 "${ROOT}/shell_v5/prepare_socket_pnr.py" \
  --raw-json "${RAW_JSON}" \
  --ref-xdc "${REF_XDC}" \
  --out-dir "${OUT_DIR}" \
  --manifest "${MANIFEST_JSON}"

if [ "${SKIP_PNR:-0}" = "1" ]; then
  echo "SKIP_PNR=1: Stage 1c complete."
  exit 0
fi
if true; then
  echo "=== [2/4] PnR toolchain=${TOOLCHAIN} image=${PNR_IMAGE} chipdb=${CHIPDB_FILE} (seeds=${SEEDS}) ==="
  rm -f "${OUT_DIR}/passed_seed.txt" "${OUT_DIR}"/passed_seed.tmp.* "${OUT_DIR}/failed_preplace.txt"
  docker ps -aq --filter "name=^pnr_sock_s" | xargs -r docker rm -f >/dev/null 2>&1 || true

  PIDS=()
  for SEED in ${SEEDS}; do
    echo "--- Launching parallel nextpnr-xilinx kernel=${KERNEL} seed=${SEED} ---"
    (
      DOCKER_ENV_ARGS=()
      if [ "${TOOLCHAIN}" = "himbaechel" ]; then
        if [ "${HIMBAECHEL_USE_NATIVE_HEAP:-0}" != "1" ]; then
          DOCKER_ENV_ARGS+=(
            -e "NEXTPNR_TIMING_WEIGHT=12"
            -e "NEXTPNR_CRIT_EXP=7"
            -e "NEXTPNR_PLACER_BETA=0.40"
            -e "NEXTPNR_PLACER_ALPHA=0.08"
            -e "NEXTPNR_SPREAD_X=2"
            -e "NEXTPNR_SPREAD_Y=1"
            -e "NEXTPNR_HPWL_X=1"
            -e "NEXTPNR_HPWL_Y=2"
          )
        fi
        if [ -n "${HIMBAECHEL_REFINE_DIA:-}" ]; then
          DOCKER_ENV_ARGS+=(-e "NEXTPNR_REFINE_DIA=${HIMBAECHEL_REFINE_DIA}")
        fi
        DOCKER_ENV_ARGS+=(-e "HIMBAECHEL_EXTRA_ARGS=${HIMBAECHEL_EXTRA_ARGS---router2-heatmap /work/r2_hm}")
      else
        DOCKER_ENV_ARGS+=(
          -e "NEXTPNR_TIMING_WEIGHT=12"
          -e "NEXTPNR_CRIT_EXP=7"
          -e "NEXTPNR_PLACER_BETA=0.40"
          -e "NEXTPNR_PLACER_ALPHA=0.08"
          -e "NEXTPNR_REFINE_DIA=18"
          -e "NEXTPNR_SPREAD_X=2"
          -e "NEXTPNR_SPREAD_Y=1"
          -e "NEXTPNR_HPWL_X=1"
          -e "NEXTPNR_HPWL_Y=2"
        )
      fi
      docker run --rm --name "pnr_sock_s${SEED}" \
        "${DOCKER_ENV_ARGS[@]}" \
        -e "TOOLCHAIN=${TOOLCHAIN}" \
        -e "CHIPDB_FILE=${CHIPDB_FILE}" \
        -e "PNR_SEED=${SEED}" \
        -e "PNR_TIMEOUT=${PNR_TIMEOUT:-3300s}" \
        -e "MIN_CTRL_MHZ=${MIN_CTRL_MHZ}" \
        -e "TARGET_CLK_MHZ=${TARGET_CLK_MHZ}" \
        -e "SOCKET_TOP_JSON=/work/top_socket.json" \
        -v "${OUT_DIR}:/work" \
        -v "${GEN_DIR}:/gen:ro" \
        -v "${CHIPDB_DIR}:/chipdb:ro" \
        "${PNR_IMAGE}" \
        bash -lc '
          set -euo pipefail
          cd /work
          LOG="pnr_${PNR_SEED}.log"
          FASM="top_${PNR_SEED}.fasm"
          rm -f "${FASM}"
          if [ "${TOOLCHAIN}" = "himbaechel" ]; then
            EXTRA_ARR=()
            if [ -n "${HIMBAECHEL_EXTRA_ARGS:-}" ]; then
              read -r -a EXTRA_ARR <<< "${HIMBAECHEL_EXTRA_ARGS}"
            fi
            timeout --kill-after=10s "${PNR_TIMEOUT}" nextpnr-himbaechel \
              --chipdb "/chipdb/${CHIPDB_FILE}" \
              --device xc7k480tffg1156-2 \
              -o xdc=ypcb_socket.xdc \
              --json top_socket.json \
              --pre-place /gen/pre_place_socket_gen.py \
              -o fasm="${FASM}" \
              --freq 100 --timing-allow-fail --seed "${PNR_SEED}" \
              "${EXTRA_ARR[@]}" > "${LOG}" 2>&1 || true
          else
            timeout --kill-after=10s "${PNR_TIMEOUT}" nextpnr-xilinx \
              --chipdb "/chipdb/${CHIPDB_FILE}" \
              --xdc ypcb_socket.xdc \
              --json top_socket.json \
              --pre-place /gen/pre_place_socket_gen.py \
              --fasm "${FASM}" \
              --freq 100 --timing-allow-fail --seed "${PNR_SEED}" > "${LOG}" 2>&1 || true
          fi
          if grep -qE "Error occurred while executing Python script|Traceback \(most recent call last\)" "${LOG}" 2>/dev/null; then
            echo "${PNR_SEED}" > /work/failed_preplace.txt
            exit 1
          fi
          test -s "${FASM}" || exit 2

          python3 - <<'\''PY'\''
import json, os, re
from pathlib import Path

seed = os.environ["PNR_SEED"]
min_ctrl = float(os.environ["MIN_CTRL_MHZ"])
target_clk = float(os.environ["TARGET_CLK_MHZ"])
log = Path(f"/work/pnr_{seed}.log").read_text(encoding="utf-8", errors="replace")
clk_names = json.loads(Path("/work/clock_names.json").read_text(encoding="utf-8"))
Q = chr(39)

assert "0 errors" in log, f"seed={seed}: expected 0 errors"
unmatched = [
    ln for ln in log.splitlines()
    if "create_clock" in ln and any(w in ln.lower() for w in ("not found", "unmatched", "failed", "warning"))
]
assert not unmatched, f"seed={seed}: unmatched create_clock lines: {unmatched}"
overused = re.findall(r"overused\s*=\s*(\d+)", log)
if overused:
    assert int(overused[-1]) == 0, f"seed={seed}: non-zero overused={overused[-1]}"

post_log = log.split("Running router2...")[-1]
clk_re = re.compile(r"Max frequency for clock\s+" + Q + r"([^" + Q + r"]+)" + Q + r":\s*([\d.]+)\s*MHz\s*\((PASS|FAIL)\s+at\s+([\d.]+)\s*MHz\)")
clks = clk_re.findall(post_log)
assert clks, f"seed={seed}: no post-route Max frequency lines found"
by_name = {}
print(f"Post-route clock summary (seed={seed}):")
for name, fmax, st, tgt in clks:
    print(f"  {name}: {fmax} MHz ({st} at {tgt} MHz)")
    by_name[name] = float(fmax)

def get_fmax(candidates, label):
    for c in candidates:
        if c in by_name:
            return c, by_name[c]
    raise AssertionError(f"seed={seed}: clock {label} not found among {sorted(by_name)}")

u_n, u_f = get_fmax([clk_names["user_clk_out"], "user_clk_out", "u_diff_clks.clk_pcie250"], "user_clk_out")
d125_n, d125_f = get_fmax([clk_names["dma_clk_125m"], "dma_clk_125m", "u_pcie_x8.PIPE_DCLK_IN"], "dma_clk_125m")
c_n, c_f = get_fmax([clk_names["controller_clk"], "controller_clk"], "controller_clk")
d0_n, d0_f = get_fmax([clk_names["clk200_0"], "clk200_0_bufg"], "clk200_0")
d1_n, d1_f = get_fmax([clk_names["clk200_1"], "clk200_1_bufg"], "clk200_1")
ic_n, ic_f = get_fmax([clk_names["icap_clk_20m"], "icap_clk_20m"], "icap_clk_20m")
pclk_found = [(n, f) for n, f in by_name.items() if "PIPE_PCLK" in n or "PIPE_OOBCLK" in n]

fails = []
if u_f < 250.0: fails.append(f"{u_n}={u_f:.2f} < 250.0")
if d125_f < 125.0: fails.append(f"{d125_n}={d125_f:.2f} < 125.0")
if c_f < min_ctrl: fails.append(f"{c_n}={c_f:.2f} < {min_ctrl:.1f}")
d0_gate = 200.0 if "comp_clk" in clk_names else target_clk
if d0_f < d0_gate - 0.02: fails.append(f"{d0_n}={d0_f:.2f} < {d0_gate:.2f}")
if "comp_clk" in clk_names:
    comp_n, comp_f = get_fmax([clk_names["comp_clk"], "comp_clk"], "comp_clk")
    if comp_f < target_clk - 0.02: fails.append(f"{comp_n}={comp_f:.2f} < {target_clk:.2f}")
if d1_f < 200.0: fails.append(f"{d1_n}={d1_f:.2f} < 200.0")
if ic_f < 33.33: fails.append(f"{ic_n}={ic_f:.2f} < 33.33")
for pn, pf in pclk_found:
    if pf < 250.0: fails.append(f"{pn}={pf:.2f} < 250.0")

if fails:
    msg = f"SEED_{seed}_FMAX_FAIL: " + "; ".join(fails)
    print(msg)
    with open(f"/work/pnr_{seed}.log", "a", encoding="utf-8") as lf:
        lf.write("\n" + msg + "\n")
    raise SystemExit(2)

tmp = Path(f"/work/passed_seed.tmp.{seed}")
tmp.write_text(f"{seed}\n", encoding="utf-8")
os.replace(tmp, "/work/passed_seed.txt")
print(f"STAGE2_SOCKET_PNR_PASS seed={seed}")
PY
        '
    ) &
    PIDS+=("$!")
  done

  PASSED_SEED=""
  while true; do
    if [ -s "${OUT_DIR}/failed_preplace.txt" ]; then
      BAD_SEED="$(cat "${OUT_DIR}/failed_preplace.txt" | tr -d '[:space:]')"
      docker ps -aq --filter "name=^pnr_sock_s" | xargs -r docker rm -f >/dev/null 2>&1 || true
      wait || true
      echo "FATAL: pre_place Python error on seed=${BAD_SEED}:"
      tail -n 35 "${OUT_DIR}/pnr_${BAD_SEED}.log" || true
      exit 1
    fi
    if [ -s "${OUT_DIR}/passed_seed.txt" ]; then
      PASSED_SEED="$(cat "${OUT_DIR}/passed_seed.txt" | tr -d '[:space:]')"
      echo "=== EARLY EXIT: seed=${PASSED_SEED} PASSED Stage 2! Stopping remaining containers ==="
      docker ps -aq --filter "name=^pnr_sock_s" | xargs -r docker rm -f >/dev/null 2>&1 || true
      wait || true
      cp -f "${OUT_DIR}/top_${PASSED_SEED}.fasm" "${OUT_DIR}/top_socket.fasm"
      cp -f "${OUT_DIR}/pnr_${PASSED_SEED}.log" "${OUT_DIR}/pnr_socket.log"
      echo "SELECTED_SEED=${PASSED_SEED}"
      grep -E "HeAP Placer Time|overused=0|Max frequency for clock|PRE_PLACE_REGION|PRE_PLACE_COMPUTE_DSP_COUNT" "${OUT_DIR}/pnr_socket.log" | tail -n 35 || true
      break
    fi
    ALIVE=0
    for PID in "${PIDS[@]}"; do
      if kill -0 "${PID}" 2>/dev/null; then
        ALIVE=1
      fi
    done
    if [ "${ALIVE}" = "0" ]; then
      break
    fi
    sleep 3
  done

  if [ -z "${PASSED_SEED}" ]; then
    echo "ERROR: All parallel seeds (${SEEDS}) failed Stage 2 Fmax gates!"
    for SEED in ${SEEDS}; do
      echo "--- Summary seed=${SEED} ---"
      grep -E "HeAP Placer Time|overused=|SEED_${SEED}_FMAX_FAIL|Max frequency for clock|PRE_PLACE_REGION|ERROR|AssertionError|Killed" "${OUT_DIR}/pnr_${SEED}.log" 2>/dev/null | tail -n 20 || true
    done
    exit 1
  fi
fi

echo "=== [3/4 + 4/4] FASM patch/audit + fasm2frames + xc7frames2bit ==="
docker run --rm -e "KERNEL=${KERNEL}" -e "PRJXRAY_DB_ROOT=${PRJXRAY_DB_ROOT}" -v "${OUT_DIR}:/work" "${PACK_IMAGE}" bash -lc '
  set -euo pipefail
  cd /work
  python3 - <<'\''PY'\''
import json, re
from pathlib import Path

Q = chr(39)
meta = json.loads(Path("/work/bram_meta.json").read_text(encoding="utf-8"))
PCIE_MIM_TILES = {
    "BRAM_L_X108Y200", "BRAM_L_X108Y205", "BRAM_L_X108Y210", "BRAM_L_X108Y215",
    "BRAM_L_X108Y220", "BRAM_L_X114Y190", "BRAM_L_X114Y195", "BRAM_L_X114Y225",
}

raw_lines = Path("/work/top_socket.fasm").read_text(encoding="utf-8").splitlines()

# 1. Zero fabric-routed OSERDESE2 OCLK/OCLKM and forbidden IOI CLKDIV/SING pips
bad_oclk = [ln for ln in raw_lines if ("IOI_OCLK_" in ln or "IOI_OCLKM_" in ln) and "IMUX" in ln]
assert len(bad_oclk) == 0, f"Found fabric-routed OSERDESE2 clock(s): {bad_oclk[:5]}"
bad_clkdiv_imux = [ln for ln in raw_lines if "_CLKDIV" in ln and "IMUX8_" in ln]
assert len(bad_clkdiv_imux) == 0, f"Found forbidden _CLKDIV<-IMUX8_ pip(s): {bad_clkdiv_imux[:5]}"
bad_sing_clk = [ln for ln in raw_lines if "_SING" in ln and "IOI_ILOGIC0_CLK.IOI_LEAF_GCLK0" in ln]
assert len(bad_sing_clk) == 0, f"Found forbidden _SING IOI_ILOGIC0_CLK<-IOI_LEAF_GCLK0 pip(s): {bad_sing_clk[:5]}"

# 2. VREF_750_MV (6 HR banks) & RXCDR_CFG[63]=1 (8 GTX channels)
v750_existing = v675_patched = rxcdr_patched = rxcdr_already_ok = 0
rxcdr_re = re.compile(r"^(.*\.RXCDR_CFG\[71:0\]\s*=\s*72" + Q + r"b00000011)0([01]{63})$")
rxcdr_ok_re = re.compile(r"^.*\.RXCDR_CFG\[71:0\]\s*=\s*72" + Q + r"b000000111[01]{63}$")
out = []
for ln in raw_lines:
    if ".VREF.V_750_MV" in ln:
        v750_existing += 1
    elif ".VREF.V_675_MV" in ln:
        ln = ln.replace(".VREF.V_675_MV", ".VREF.V_750_MV")
        v675_patched += 1
    m = rxcdr_re.match(ln)
    if m:
        out.append(m.group(1) + "1" + m.group(2))
        rxcdr_patched += 1
    else:
        if rxcdr_ok_re.match(ln):
            rxcdr_already_ok += 1
        out.append(ln)
assert v750_existing + v675_patched == 6
assert rxcdr_patched + rxcdr_already_ok == 8
print(f"VREF_750_MV={v750_existing}+{v675_patched} RXCDR_CFG_b63={rxcdr_already_ok}+{rxcdr_patched}")

# 3. Exact 8 GTX tiles + CLK_COR 27/29 + QPLL Upper Band + GTGREFCLK
out_set = set(out)
expected_gtx = sorted([
    "GTX_CHANNEL_3_X309Y306", "GTX_CHANNEL_2_X309Y295", "GTX_CHANNEL_1_X309Y277", "GTX_CHANNEL_0_X309Y266",
    "GTX_CHANNEL_3_X309Y254", "GTX_CHANNEL_2_X309Y243", "GTX_CHANNEL_1_X309Y225", "GTX_CHANNEL_0_X309Y214",
])
text_pre = "\n".join(out) + "\n"
gtx_tiles = sorted(set(re.findall(r"GTX_CHANNEL_\d+_X\d+Y\d+", text_pre)))
assert gtx_tiles == expected_gtx, f"Unexpected GTX tiles: {gtx_tiles}"
for tile in expected_gtx:
    assert f"{tile}.GTXE2_CHANNEL.CLK_COR_MIN_LAT[5:0] = 6{Q}b011011" in out_set
    assert f"{tile}.GTXE2_CHANNEL.CLK_COR_MAX_LAT[5:0] = 6{Q}b011101" in out_set

assert "GTX_COMMON_X309Y283" in text_pre and "GTX_COMMON_X309Y231" in text_pre
qpll_old_re = re.compile(r"^(GTX_COMMON_X\d+Y\d+\.GTXE2_COMMON\.QPLL_CFG\[26:0\]\s*=\s*27" + Q + r"b00001101000000000011)1(000001)$")
qpll_ok_re = re.compile(r"^GTX_COMMON_X\d+Y\d+\.GTXE2_COMMON\.QPLL_CFG\[26:0\]\s*=\s*27" + Q + r"b000011010000000000110000001$")
qpll_cfg_patched = qpll_cfg_already = 0
out_q = []
for ln in out:
    m_q = qpll_old_re.match(ln)
    if m_q:
        out_q.append(m_q.group(1) + "0" + m_q.group(2))
        qpll_cfg_patched += 1
    else:
        if qpll_ok_re.match(ln):
            qpll_cfg_already += 1
        out_q.append(ln)
out = out_q
out_set = set(out)
assert qpll_cfg_patched + qpll_cfg_already == 2
assert "GTX_COMMON_X309Y231.GTXE2_COMMON_GTGREFCLK.GTXE2_CLK0_2" in out_set
print(f"QPLL_CFG patched={qpll_cfg_patched} already_ok={qpll_cfg_already} + GTGREFCLK PASS")

# 4. BUFGCTRL pclk_i1 glitch-free patch
bufg_slots = {}
bufg_re = re.compile(r"^(CLK_BUFG_\w+\.BUFGCTRL\.BUFGCTRL_X\d+Y\d+)\.(.+)$")
for ln in out:
    m = bufg_re.match(ln)
    if m:
        bufg_slots.setdefault(m.group(1), set()).add(m.group(2))
dual_slots = [k for k, v in bufg_slots.items() if "ZINV_CE0" in v and "ZINV_CE1" in v]
assert len(dual_slots) == 1
pclk_slot = dual_slots[0]
strip_ignore = {f"{pclk_slot}.IS_IGNORE0_INVERTED", f"{pclk_slot}.IS_IGNORE1_INVERTED"}
stripped_cnt = sum(1 for ln in out if ln in strip_ignore)
assert stripped_cnt in (0, 2), f"Unexpected pclk_i1 IS_IGNORE count: {stripped_cnt}"
out = [ln for ln in out if ln not in strip_ignore]
out_set = set(out)
assert all(ln not in out_set for ln in strip_ignore)
print(f"BUFGCTRL pclk_i1 ({pclk_slot}) stripped={stripped_cnt} IS_IGNORE0/1 PASS")

# 5. No PL_FAST_TRAIN, no .SRL
assert "PL_FAST_TRAIN" not in text_pre
assert not [ln for ln in out if ".SRL" in ln]

# 6. Split BRAM audit/patch (16 MIM halves + dynamic SDP halves; keep Y0 READ_WIDTH_A_18 clear per Vivado 2026.1)
in_use_all = [ln for ln in out if re.match(r"^BRAM_[LR]_X\d+Y\d+\.RAMB18_Y[01]\.IN_USE$", ln)]
mim_in_use = [ln for ln in in_use_all if ln.split(".")[0] in PCIE_MIM_TILES]
sdp_in_use = [ln for ln in in_use_all if ln.split(".")[0] not in PCIE_MIM_TILES]
exp_sdp = (meta["shell_r36"] - 8) * 2 + meta["shell_r18"] + meta["compute_r36"] * 2 + meta["compute_r18"]
print(f"BRAM RAMB18 IN_USE: total={len(in_use_all)} mim={len(mim_in_use)} sdp={len(sdp_in_use)} (exp {exp_sdp})")
assert len(mim_in_use) == 16
assert len(sdp_in_use) == exp_sdp, f"Expected {exp_sdp} SDP RAMB18 halves, got {len(sdp_in_use)}"

for ln in mim_in_use:
    pref = ln[:-len(".IN_USE")]
    for feat in (
        f"{pref}.DOB_REG", f"{pref}.ZINV_REGCLKB", f"{pref}.READ_WIDTH_A_9",
        f"{pref}.WRITE_WIDTH_B_9", f"{pref}.RSTREG_PRIORITY_A_RSTREG", f"{pref}.RSTREG_PRIORITY_B_RSTREG",
    ):
        if feat not in out_set:
            out.append(feat)
            out_set.add(feat)

dob_reg_re = re.compile(r"^(BRAM_([LR])_X(\d+)Y(\d+))\.RAMB18_Y([01])\.DOB_REG$")
dob_reg_entries = []
for ln in out:
    m = dob_reg_re.match(ln)
    if m:
        assert m.group(1) in PCIE_MIM_TILES, f"FORBIDDEN DOB_REG on non-MIM BRAM {ln}!"
        dob_reg_entries.append((m.group(1), m.group(2), int(m.group(3)), int(m.group(4)), int(m.group(5))))
assert len(dob_reg_entries) == 16

base_lines = list(out)
regclkb_ok = 0
regclkb_patched = 0
for tile, side, x, y, half in dob_reg_entries:
    clk_pin = ("CLK_L" if side == "L" else "CLK") + str(half)
    src_pref = f"INT_{side}_X{x}Y{y + 1}.{clk_pin}."
    src_hits = [ln for ln in base_lines if ln.startswith(src_pref)]
    assert len(src_hits) == 1
    gclk_src = src_hits[0][len(src_pref):]
    dst_pref = f"INT_{side}_X{x}Y{y}.{clk_pin}."
    int_regclk = f"{dst_pref}{gclk_src}"
    half_ch = "L" if half == 0 else "U"
    bram_ppip = f"{tile}.BRAM_FIFO36_REGCLKB{half_ch}.BRAM_CLK{half}_0"
    if int_regclk in out_set:
        regclkb_ok += 1
    else:
        out.append(int_regclk)
        out_set.add(int_regclk)
        regclkb_patched += 1
    if bram_ppip not in out_set:
        out.append(bram_ppip)
        out_set.add(bram_ppip)
assert regclkb_ok + regclkb_patched == 16, f"Unexpected MIM REGCLKB count: ok={regclkb_ok} patched={regclkb_patched}"
print(f"MIM REGCLKB ok={regclkb_ok} patched={regclkb_patched}")

y0_rwa18 = y1_rwa18 = 0
for ln in sdp_in_use:
    pref = ln[:-len(".IN_USE")]
    for bad in (f"{pref}.DOA_REG", f"{pref}.DOB_REG", f"{pref}.ZINV_REGCLKB", f"{pref}.READ_WIDTH_A_9", f"{pref}.WRITE_WIDTH_B_9"):
        assert bad not in out_set, f"FORBIDDEN MIM feature {bad} found on SDP BRAM!"
    req_sdp = [
        f"{pref}.SDP_READ_WIDTH_36", f"{pref}.SDP_WRITE_WIDTH_36",
        f"{pref}.READ_WIDTH_B_18", f"{pref}.WRITE_WIDTH_A_18", f"{pref}.WRITE_WIDTH_B_18",
        f"{pref}.ZINV_CLKARDCLK", f"{pref}.ZINV_CLKBWRCLK", f"{pref}.ZINV_ENARDEN", f"{pref}.ZINV_ENBWREN",
    ]
    missing_sdp = [req for req in req_sdp if req not in out_set]
    assert not missing_sdp, f"Missing SDP BRAM features on {pref}: {missing_sdp}"
    if f"{pref}.READ_WIDTH_A_18" in out_set:
        if ".RAMB18_Y0" in pref: y0_rwa18 += 1
        else: y1_rwa18 += 1
print(f"SDP BRAM audit PASS: {len(sdp_in_use)} halves clean (READ_WIDTH_A_18: Y0={y0_rwa18} Y1={y1_rwa18}; Vivado 2026.1 leaves Y0 clear)")

# 7. PCIE_BOT Gen2 x8 + diff osc + ICAP + DSP count check
pcie_joined = "\n".join(ln for ln in out if "PCIE_BOT_X279Y219.PCIE." in ln)
for tok in ("ALLOW_X8_GEN2", "TRN_DW", "USER_CLK2_DIV2"):
    assert f"PCIE_BOT_X279Y219.PCIE.{tok}" in pcie_joined
assert any("LIOB33_X0Y71" in ln and "IN_DIFF" in ln for ln in out)
assert any("LIOB33_X0Y321" in ln and "IN_DIFF" in ln for ln in out)
assert sum(1 for ln in out if "ICAP" in ln) >= 1
dsp_fasm = len(set(re.findall(r"DSP_[LR]_X\d+Y\d+\.DSP48\.DSP_[01]", "\n".join(out))))
print(f"DSP48 FASM used={dsp_fasm} (json={meta['\''dsp48e1'\'']})")
assert dsp_fasm == meta["dsp48e1"], f"DSP48 FASM mismatch: {dsp_fasm} != {meta['\''dsp48e1'\'']}"

Path("/work/top_socket_patched.fasm").write_text("\n".join(out) + "\n", encoding="utf-8")
print("STAGE3_SOCKET_FASM_AUDIT_PASS")
PY

  fasm2frames --part xc7k480tffg1156-2 \
    --db-root "${PRJXRAY_DB_ROOT}" \
    top_socket_patched.fasm > top_socket.frames

  xc7frames2bit \
    --part_file "${PRJXRAY_DB_ROOT}/xc7k480tffg1156-2/part.yaml" \
    --part_name xc7k480tffg1156-2 \
    --frm_file top_socket.frames \
    --output_file "ypcb_socket_${KERNEL}.bit"
'

ls -lh "${OUT_DIR}/ypcb_socket_${KERNEL}.bit"
sha256sum "${OUT_DIR}/ypcb_socket_${KERNEL}.bit"
echo "SOCKET_PNR_AND_BITSTREAM_DONE: ${KERNEL}"
