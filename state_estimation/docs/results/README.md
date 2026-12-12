# State-estimation results (AutoDRIVE simulator)

Small result files behind the numbers in `state_estimation/tools/README.md`. Recorded bags stay local
(`~/ws/bags/`, hundreds of MB each). Ground truth is used here only to score, never at race time.

| File | What it is |
| --- | --- |
| `map_scores.txt` | `map_error.py` wall error of every map against the ground-truth map (median / p90 / p99 / max, share of reference walls found within 10 cm, fitted scale). |
| `map_overlays/*.png` | `map_error.py --png`: reference walls grey, map walls coloured by error. `race_b*` = new Cartographer config on the three compete recordings, `practice_*` = the three methods on the practice recording, `stb_193850` = slam_toolbox on compete recording 1. |
| `speed_sweeps/gt_compete_*.csv` | `speed_sweep.py`, SynPF on the ground-truth compete map (2026-12-08, last file after the reset-detector fix). |
| `speed_sweeps/carto_live_compete_*.csv` | Same sweep on the Cartographer map from live shadow mapping, compete track, with the odometry speed fix (2026-12-11). The sim's lap counter was unreliable in this run. |
| `speed_sweeps/carto_practice_*` | Same sweep on the Cartographer practice map `carto_practice` (2026-12-12), plus the console output. |

Maps used for racing are in `supervisor/stack_master/maps/carto_live_compete` and `.../carto_practice`
(raceline from `gen_raceline_dir.sh`). World->map calibrations for scoring (`theta tx ty`):
`carto_live_compete` `90.509 3.3538 -0.8983`, `carto_practice` `259.265 0.3450 -1.4206` (ground-truth
calibration of `iros_2026_gt` composed with the `map_error.py` alignment).
