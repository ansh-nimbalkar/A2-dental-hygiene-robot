#!/usr/bin/env bash
# Read-only offline setup check. No robot required, no motion commands.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
source scripts/source_ros.sh --underlays-only
printf '\n== Required files ==\n'
for f in calibration/ur5e_kinematics.yaml calibration/cameras.real.yaml \
         calibration/workcell.real.yaml src/dental_perception/config/perception.real.yaml; do
  test -f "$f" || { printf 'MISSING %s\n' "$f" >&2; exit 2; }
  printf 'FOUND %s\n' "$f"
done
printf '\n== Python checks ==\n'
python3 -m py_compile scripts/launch/mvp_real.launch.py scripts/tests/preflight_real_offline.py
python3 scripts/tests/preflight_real_offline.py \
  --mode preview --home-mode current_state \
  --cameras calibration/cameras.real.yaml \
  --workcell calibration/workcell.real.yaml \
  --perception src/dental_perception/config/perception.real.yaml \
  --kinematics "$PWD/calibration/ur5e_kinematics.yaml"
printf '\nReadiness only. This DOES NOT authorize physical robot motion.\n'
