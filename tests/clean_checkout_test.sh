#!/usr/bin/env bash
# Clean-copy test: copy only the files that would be published into an empty directory and run the documented commands.
#   tests/clean_checkout_test.sh /path/to/empty/dir
# Optional: ISAAC=/path/to/isaac-sim/python.sh  NEWTON_PY=/path/to/newton/env/bin/python  WISEPACK_SRC=/path/to/wisepack/checkout
set -uo pipefail
SRC="$(cd "$(dirname "$0")/.." && pwd)"
DST="${1:?target directory}"
[[ -e "$DST" && -n "$(ls -A "$DST" 2>/dev/null)" ]] && { echo "target is not empty"; exit 2; }
mkdir -p "$DST"
(cd "$SRC" && git ls-files -co --exclude-standard -z | rsync -a --from0 --files-from=- ./ "$DST"/)
cd "$DST"
pass=0; fail=0
step() { local name="$1"; shift; if "$@" > "step.out" 2>&1; then echo "PASS  $name"; pass=$((pass+1)); else echo "FAIL  $name"; tail -5 step.out | sed 's/^/      /'; fail=$((fail+1)); fi; }
skip() { echo "SKIP  $1"; }

echo "files: $(find . -type f | wc -l), size: $(du -sh . | cut -f1)"
step "no private or local directories in the copy" bash -c '! ls -d references local_assets .venv experiments/interoperability/third_party experiments/interoperability/.envs 2>/dev/null | grep -q .'
step "no machine-specific paths in documents, scripts, configuration and raw records" bash -c '! grep -rlE "(^|[^[:alnum:]_.>-])/(data|home)/[a-z]" --include=*.md --include=*.py --include=*.sh --include=*.yaml --include=*.txt --include=*.json --include=*.log . | grep -v "clean_checkout_test.sh" | grep -q .'
step "licence files and robot model are present" bash -c 'ls LICENSE THIRD_PARTY_NOTICES.md licenses/Apache-2.0.txt experiments/interoperability/local_assets/panda_1bin/workcell_flat.usda experiments/interoperability/local_assets/panda_1bin/workcell.xml experiments/interoperability/local_assets/panda/workcell.xml > /dev/null'
step "README image and document links resolve" python3 - <<'PY'
import os, re, sys
bad = []
for doc in ("README.md", "docs/architecture.md", "docs/installation.md", "docs/asset-provenance.md", "results/proposal-evidence.md", "results/performance-report.md",
            "experiments/interoperability/README.md", "experiments/interoperability/results/proposal-summary.md", "experiments/interoperability/results/interoperability-report.md"):
    for link in re.findall(r"\]\(([^)#]+)\)", open(doc).read()):
        if link.startswith("http"): continue
        if not os.path.exists(os.path.normpath(os.path.join(os.path.dirname(doc), link))): bad.append((doc, link))
print(bad); sys.exit(1 if bad else 0)
PY
step "create environment (docs/installation.md 1)" bash -c 'python3 -m venv .venv && .venv/bin/pip install -q -r requirements.txt'
PY=.venv/bin/python
cp results/facility-inventory.json inventory.shipped.json
step "build_assets.py" $PY scripts/build_assets.py
step "build_facility.py" $PY scripts/build_facility.py
step "generated inventory equals the shipped one" cmp results/facility-inventory.json inventory.shipped.json
step "export_inventory.py (USD matches inventory)" $PY scripts/export_inventory.py --csv results/facility-inventory.csv
step "tests/test_facility.py" $PY tests/test_facility.py
step "demo_mujoco_cell.py (one-container cell loads and runs in MuJoCo)" env MUJOCO_GL=egl $PY scripts/demo_mujoco_cell.py --shot local_assets/shots/cell_mujoco.png
step "activate_area_physics.py" $PY scripts/activate_area_physics.py --area area_022
step "export_area_flat.py (area)" $PY scripts/export_area_flat.py --stage scenes/areas/area_022_physics.usda --out local_assets/bench/area_022_flat.usda
step "make_composite.py" $PY scripts/make_composite.py --out local_assets/shots/composite.png
step "reported raw measurements are present" bash -c 'ls results/raw/isaac_facility_static.json results/raw/mujoco_area_022_nall.json results/raw/render_stats_facility.json experiments/interoperability/results/raw/tables.md > /dev/null'
if [[ -n "${WISEPACK_SRC:-}" ]]; then
  mkdir -p experiments/interoperability/third_party && ln -s "$WISEPACK_SRC" experiments/interoperability/third_party/wisepack
  step "Phase 0 model checks, one-container cell with robot (MuJoCo)" bash -c "cd experiments/interoperability && MUJOCO_GL=egl ../../$PY scripts/check_mujoco.py --robot panda_1bin | grep -q 'ALL PASS'"
  step "Phase 0 model checks, two-container cell with robot (MuJoCo)" bash -c "cd experiments/interoperability && MUJOCO_GL=egl ../../$PY scripts/check_mujoco.py --robot panda | grep -q 'ALL PASS'"
  step "WISEPACK controller packs 4 pipes in MuJoCo, 5 seeds, 20 of 20" bash -c "cd experiments/interoperability && MUJOCO_GL=egl ../../$PY mujoco/run_manipulation.py --robot panda_1bin --grip weld --count 4 --seeds 5 --tag demo | grep -q '\"success_pipes\": 20'"
else skip "robot experiment in MuJoCo (set WISEPACK_SRC)"; fi
if [[ -n "${NEWTON_PY:-}" ]]; then
  export WARP_CACHE_PATH="$DST/.warp-cache"
  step "USD -> MJCF of the one-container cell with Newton" bash -c "cd experiments/interoperability && $NEWTON_PY scripts/route_c_newton.py models/panda_1bin/cell_only_neutral.usda ../../local_assets/bench/cell_only_reconverted.xml"
  step "USD -> MJCF of the cell with the robot with Newton" bash -c "cd experiments/interoperability && $NEWTON_PY scripts/route_c_newton.py local_assets/panda_1bin/workcell_neutral.usda ../../local_assets/bench/workcell_reconverted.xml"
  step "USD -> MJCF of area_022 with Newton" bash -c "cd experiments/interoperability && $NEWTON_PY scripts/route_c_newton.py ../../local_assets/bench/area_022_flat.usda ../../local_assets/bench/area_022.xml"
  step "bench_mujoco.py on the converted area" $PY scripts/bench_mujoco.py --xml local_assets/bench/area_022.xml --settle-seconds 1 --sim-seconds 2
  step "export_area_flat.py (facility) and Viser viewer answers on localhost" bash -c "$PY scripts/export_area_flat.py --stage scenes/facility/facility.usda --out local_assets/view/facility_flat.usda && $NEWTON_PY scripts/view_viser.py --usd local_assets/view/facility_flat.usda --seconds 5 --port 8091 | grep -q 'HTTP 200'"
else skip "Newton steps (set NEWTON_PY)"; fi
if [[ -n "${ISAAC:-}" ]]; then
  isaac() { env -u PYTHONPATH -u ROS_DISTRO -u AMENT_PREFIX_PATH "$ISAAC" "$@"; }
  step "Isaac Sim loads the facility (50 areas)" bash -c "env -u PYTHONPATH -u ROS_DISTRO -u AMENT_PREFIX_PATH $ISAAC scripts/load_scene.py --scene facility --camera facility_isometric --view cutaway | grep '^\[load\]' | grep -q '\"areas\": 50'"
  step "Isaac Sim loads one area" bash -c "env -u PYTHONPATH -u ROS_DISTRO -u AMENT_PREFIX_PATH $ISAAC scripts/load_scene.py --scene area_022 | grep '^\[load\]' | grep -q '\"instances\": 838'"
  step "Isaac Sim loads the one-container workcell with its robot" bash -c "env -u PYTHONPATH -u ROS_DISTRO -u AMENT_PREFIX_PATH $ISAAC scripts/load_scene.py --scene workcell | grep '^\[load\]' | grep '\"robot_loaded\": true' | grep -q '\"articulation_links\": 1[0-9]'"
  step "Isaac Sim physics benchmark on the activated area" bash -c "env -u PYTHONPATH -u ROS_DISTRO -u AMENT_PREFIX_PATH $ISAAC scripts/bench_isaac.py --stage scenes/areas/area_022_physics.usda --steps 120 --settle 60 | grep '^\[bench\]' | grep -q '\"dynamic_bodies\": 762'"
else skip "Isaac Sim steps (set ISAAC)"; fi
rm -f step.out
echo "passed $pass, failed $fail"
exit $fail
