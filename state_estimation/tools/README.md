# State estimation tools

Diagnostics and offline map tools used to find and verify the localization fixes. They aren't ROS packages
(`COLCON_IGNORE`). Run them with plain `python3` in a sourced workspace while the stack and the AutoDRIVE
simulator are running.

**Most of them read the simulator's ground truth** (`/autodrive/roboracer_1/odom`), which the IROS rules forbid
at race time. Use them for practice, testing and debugging only; nothing in the race stack depends on them.

Many take the world→map transform of a map as `THETA_DEG TX TY`. For the `_gt` maps, from the map builder:
- practice `iros_2026_gt`: `90.997 3.107 -0.921`
- compete `iros_2026_compete_gt`: `90.491 2.643 -0.897`

## race/
| Script | Use |
|---|---|
| `race.sh [--compete] [--rviz] [--no-race] [--loc synpf\|slam] [--shadow] [--sim-dir DIR]` | One-command launcher: base system, Windows simulator, time trials and a live laps/collisions line. Copy it to `~/ws/race.sh`. Setup on a new laptop: [`../docs/SETUP.md`](../docs/SETUP.md). `--rviz` opens `race/autodrive.rviz` (map, scan, raceline, track bounds, poses, controller markers; `RVIZ_CFG` overrides). |

## map_building/ (offline, practice sessions)
| Script | Use |
|---|---|
| `record_gt_scans.py OUT.npz SECONDS` | Record raw lidar scans paired with the ground-truth pose (same simulator frame). |
| `build_gt_map.py OUT_DIR NAME REC.npz... --ref OLD.yaml` | Build an occupancy map (PNG + YAML + `pf_map.png`). `--ref` fits the frame to the old map with ICP, so start, sectors and orientation stay put. |
| `compare_maps.py OLD.yaml NEW.yaml OUT.png` | Wall overlay of two maps. |
| `gen_raceline.sh NEW OLD [REVERSE] [SAFETY_WIDTH]` | Install the map from `~/ws/phase3/NEW/` and run the global planner on it, without driving. |
| `gen_raceline_dir.sh NEW OLD SAFETY_WIDTH` | Repeat that until the raceline direction matches OLD's: the planner's direction choice is unstable. |
| `fix_sectors.py NEW` | Set the sector end indices to the new waypoint count. |
| `compare_racelines.py OLD.json NEW.json MAP.yaml`, `raceline_dir.py FILE.json` | Raceline length, direction, speed and wall clearance. |

## evaluation/
| Script | Use |
|---|---|
| `calib_err.py THETA TX TY [SECONDS]` | Localization error timeline against ground truth. |
| `loc_compare.py [OUT.csv]` | **No ground truth (real car):** SynPF `/pf/pose` vs the reference TF `map→base_link` (Cartographer in shadow mode, or a bag's TF in replay), with health, status, speed and CPU; CSV + summary on Ctrl+C. Usage for live and replay in the file header. |
| `speed_sweep.py THETA TX TY [--steps 0.2,0.4,0.5] [--step-time 100] [--max-col 3]` | **Ground truth, simulator only:** raises `sector_tuner`'s `global_limit` step by step during one race (files untouched, original limit restored), per step: lap times, collisions, localization error (along/cross), offset to raceline and centre, SynPF losses, simulator resets and how many were caught within 1 s. CSV in `~/ws/logs`. Start it after the car is racing and SynPF tracks. |
| `reset_cycle_log.py THETA TX TY SECONDS OUT.npy` | 40 Hz log of ground truth, odometry speed, estimate and collisions; the input for the analysis scripts below. |
| `err_where.py`, `along_profile.py`, `pass_profile.py`, `lag.py`, `lat_stats.py FILE.npy [WAYPOINTS.json]` | Where large errors happen; along-track error on the compete bottom straight (overall and per pass); estimate lag; lateral error to the raceline. |
| `collision_spots.py THETA TX TY SECONDS` | Where collisions happen, with the localization error at that moment. |
| `pose_jitter.py` | Pose jitter as the controller sees it (`map→base_link` change minus odometry motion). |
| `kidnap_test.py`, `health_check.py`, `stationary_drift.py`, `diag.py`, `map_fit.py` | Forced resets, discrimination of the health score, drift while parked, a synchronized 60 s recording, and a check of a world→map fit. |

## odometry/
| Script | Use |
|---|---|
| `odom_profile_rec.py SECONDS OUT.npz` + `odom_profile_an.py OUT.npz [R]` | Adapter `/odom` and raw-encoder distance against ground truth per 1 s window, by type (straight, curve, accelerating, braking). The encoder column assumes R = 0.0606 unless `R` is given. |
| `odom_check.py`, `scale_check.py`, `yaw_check.py` | Quick odometry distance, time-base and heading checks. |
| `steer_scale.py` | Fits the simulator's steering angle against the normalized command (expect 0.5236). |

## stalls/
| Script | Use |
|---|---|
| `stall_probe.py SECONDS OUT.npz` + `probe_an.py OUT.npz` | VM-freeze detector, plus receive and stamp gaps of the bridge's ground truth, `/scan` and `/odom`. |
| `instrument_bridge.py on/off` | Temporarily add timing to the AutoDRIVE bridge (handler phases, slow `publish()` calls, garbage collection) → `/tmp/bridge_timing.csv`, `/tmp/bridge_slow_pub.log`. **Run `off` afterwards**: it restores the original file. |
| `stall_an.py TIMING.csv PROBE.npz`, `slow_pub.py` | Correlate bridge timing with probe gaps; summarise slow publishes by topic. |

## debug/
`loc_pipeline_probe.py`, `map_consistency.py MAP.yaml SECONDS` (map against a fresh ground-truth recording),
`watchdog_test.py` (kills the localizer while driving; the car must stop), and `teach_pose.py` (seeds SynPF
from ground truth; practice only).
