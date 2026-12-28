#!/usr/bin/env bash
# Step 2: exported USD -> working MJCF, no manual step.
#
#   scripts/convert.sh [robot]            # default: panda
#
# Input : local_assets/<robot>/workcell_flat.usda   (from scripts/export_workcell.py)
# Output: local_assets/<robot>/workcell.xml         (with NVIDIA's robot; not in git)
#         models/<robot>/name_map.json, models/<robot>/workcell.patches.json
#         ${CO}.xml                      (cell without the robot; in git)
# Route : C (Newton 1.9.0 ModelBuilder.add_usd -> SolverMuJoCo(save_to_mjcf)), then
#         scripts/patch_mjcf.py. Chosen in results/conversion-matrix.md.
set -euo pipefail
EXP="$(cd "$(dirname "$(realpath "$0")")/.." && pwd)"
cd "$EXP"
ROBOT="${1:-panda}"
A="local_assets/$ROBOT"
PY=.envs/mujoco/bin/python
NEWTON=.envs/newton/bin/python
export WARP_CACHE_PATH="$EXP/.envs/.warp-cache"
mkdir -p "$A/routes" "models/$ROBOT" results/raw/routes
# robot-free cell: the Phase 0 cell keeps its original file names; other cells get their own folder
if [[ "$ROBOT" == panda ]]; then CO=models/cell_only; else CO="models/$ROBOT/cell_only"; fi

echo "== 1/5 neutral USD"
$PY scripts/prepare_usd.py "$A/workcell_flat.usda" "$A/workcell_neutral.usda"
echo "== 2/5 Newton: USD -> MJCF"
$NEWTON scripts/route_c_newton.py "$A/workcell_neutral.usda" "$A/routes/C.xml" \
    --summary "results/raw/routes/C_neutral_$ROBOT.json" 2>&1 | grep -v "^Warning: in _GetOrderedXformOps" | tail -3
echo "== 3/5 sidecar"
$PY scripts/usd_sidecar.py "$A/workcell_neutral.usda" "$A/usd_sidecar.json"
echo "== 4/5 patch"
$PY scripts/patch_mjcf.py "$A/routes/C.xml" "$A/usd_sidecar.json" "$A/workcell.xml" \
    --name-map "models/$ROBOT/name_map.json" ${PATCH_ARGS:-}
mv "$A/workcell.patches.json" "models/$ROBOT/workcell.patches.json"
echo "== 5/5 robot-free cell (committable)"
$PY scripts/prepare_usd.py "$A/workcell_flat.usda" ${CO}_neutral.usda --no-robot >/dev/null
$NEWTON scripts/route_c_newton.py ${CO}_neutral.usda "$A/routes/C_cell_only.xml" 2>&1 | grep '"route"' | cut -c1-120
$PY scripts/usd_sidecar.py ${CO}_neutral.usda "$A/usd_sidecar_cell_only.json" >/dev/null
$PY scripts/patch_mjcf.py "$A/routes/C_cell_only.xml" "$A/usd_sidecar_cell_only.json" ${CO}.xml >/dev/null
rm -f ${CO}.patches.json
sha256sum "$A"/workcell_flat.usda "$A"/workcell_neutral.usda "$A"/workcell.xml ${CO}.xml ${CO}_neutral.usda > "models/$ROBOT/checksums.sha256"
echo "done: $A/workcell.xml"
