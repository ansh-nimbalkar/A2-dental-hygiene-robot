# MTRN4231 lab overlay for A2-dental-hygiene-robot(3).zip

No core ROS 2 C++/Python motion or perception logic is modified.

New files:
- `scripts/lab/00_prepare_offline.sh`
- `scripts/lab/01_start_plan_only.sh`
- `scripts/lab/02_readonly_diagnostics.sh`
- `scripts/lab/03_execution_file_gate.sh`
- `calibration/marker_layout.cad_candidate.yaml` (CAD-only, UNAPPROVED)
- `docs/LAB_NEXT_SESSION.md` (full terminal commands)

One existing file changed for visualisation only:
- `scripts/rviz/dental_real_v5.rviz`: Fixed Frame `world` -> `base_link`.

To apply: from the parent directory of the repository, run
`unzip -o /path/to/this-overlay.zip`; read `docs/LAB_NEXT_SESSION.md`.

The known C2 high residual, unmeasured smaller marker geometry and unmeasured
collision scene are NOT fabricated or bypassed. The overlay will start a
plan-only demonstration, not automatically execute the physical UR5e.
