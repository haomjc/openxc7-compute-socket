#!/usr/bin/env bash
set -euo pipefail

# Fetches optional external IP cores into third_party/external/ (gitignored).
# These repositories carry their own licenses (see THIRD_PARTY_LICENSES.md):
#   - pcie_7x  : CERN-OHL-P-2.0 (with Xilinx Vivado Webpack EULA derived files)
#   - UberDDR3 : GPL-3.0

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
EXT_DIR="${ROOT}/third_party/external"
mkdir -p "${EXT_DIR}"

fetch_repo() {
  local name="$1" url="$2" sha="$3"
  local target="${EXT_DIR}/${name}"
  if [ -d "${target}/.git" ]; then
    echo "[skip] ${name} already exists at ${target}"
    return 0
  fi
  echo "[fetch] ${name} @ ${sha} ..."
  git init "${target}"
  git -C "${target}" remote add origin "${url}"
  git -C "${target}" fetch --depth 1 origin "${sha}"
  git -C "${target}" checkout --detach FETCH_HEAD
}

# regymm/pcie_7x PR #6 (Kintex-7 Gen2 x8 128-bit)
fetch_repo pcie_7x "https://github.com/haomjc/pcie_7x.git" "ca535c92104cb4308982c483d4d3021d2fca1e95"

# AngeloJacobo/UberDDR3 PR #49 (YPCB-00338-1P1 full-width; see also PR #47/#48)
fetch_repo uberddr3 "https://github.com/haomjc/UberDDR3.git" "734c82e4720188f761d956d5e97142a70db503b9"

echo "EXTERNAL_IP_FETCH_COMPLETE"
echo "Reminder: Combining GPL-3.0 UberDDR3 into a final bitstream subjects the combined work to GPL-3.0."
