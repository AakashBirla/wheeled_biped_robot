#!/usr/bin/env bash
# Regenerate and re-verify every WB-8 artefact from cad/parameters/robot_params.py.
#   bash scripts/build_all.sh            (inside the 'wbr' Python env, see README "Toolchain")
# Optional: source /opt/ros/jazzy/setup.bash first to include check_urdf / xacro in the checks.
set -euo pipefail
cd "$(dirname "$0")/.."
PY=${PYTHON:-python}

step() { printf '\n=== %s ===\n' "$*"; }

step "1/9 parameters";                 $PY cad/parameters/robot_params.py
step "2/9 CAD (CadQuery -> STEP/STL, mass properties)"; $PY scripts/generate_cad.py
step "3/9 URDF / Xacro / ros2_control / MJCF";          $PY scripts/generate_urdf.py
step "4/9 USD (OpenUSD)";               $PY scripts/generate_usd.py
step "5/9 motor sizing";                $PY scripts/motor_sizing.py
step "6/9 electronics BOM + PDFs";      $PY scripts/generate_electronics_docs.py
step "7/9 drawings";                    $PY scripts/generate_drawings.py
step "8/9 offline asset validation";    $PY scripts/validate_robot.py --samples "${COLL_SAMPLES:-2000}"
step "9/9 MuJoCo dynamics + Isaac-helper self-test"
$PY scripts/mujoco_harness.py
$PY scripts/selftest_isaac_utils.py
$PY scripts/generate_docs.py

echo
echo "All offline stages passed. Isaac Sim stages (run on the NVIDIA workstation):"
echo "  ./isaaclab.sh -p $(pwd)/isaac_lab/validation.py"
echo "  ./isaaclab.sh -p $(pwd)/scripts/test_articulation.py"
