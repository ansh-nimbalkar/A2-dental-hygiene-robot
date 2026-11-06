#!/usr/bin/env bash
# Does not send action goals or command motion. Run in a third terminal.
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
source scripts/source_ros.sh || exit 2
printf '\n== Nodes ==\n'
ros2 node list
printf '\n== Real joint states (up to 10 s) ==\n'
timeout 10s ros2 topic echo /joint_states --once || echo 'No /joint_states received in 10 s.'
printf '\n== Joint publisher(s) ==\n'
ros2 topic info /joint_states -v
printf '\n== Controllers ==\n'
ros2 control list_controllers
printf '\n== Dental CV previews ==\n'
python3 scripts/tests/check_dual_cv_previews.py --timeout 20
printf '\n== Marker IDs (up to 5 s) ==\n'
timeout 5s ros2 topic echo /dental/perception/marker_ids --once || echo 'No marker IDs received.'
printf '\n== Localized (up to 5 s) ==\n'
timeout 5s ros2 topic echo /dental/perception/model_localized --once || echo 'No localization status received.'
printf '\nFinished read-only diagnostics. Camera preview PASS is not a pose calibration.\n'
