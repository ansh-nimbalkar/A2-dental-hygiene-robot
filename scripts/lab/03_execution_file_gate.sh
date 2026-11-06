#!/usr/bin/env bash
# Only runs the repo's existing offline gate. Does not start execution.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
source scripts/source_ros.sh
python3 scripts/tests/preflight_real_offline.py \
  --mode execution --home-mode current_state \
  --cameras calibration/cameras.real.yaml \
  --workcell calibration/workcell.real.yaml \
  --perception src/dental_perception/config/perception.real.yaml \
  --kinematics "$PWD/calibration/ur5e_kinematics.yaml"
printf '\nFile checks passed. Physical clearance and calibration still require independent validation.\n'
