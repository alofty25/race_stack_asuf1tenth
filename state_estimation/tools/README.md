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
| `race.sh [--compete] [--rviz] [--no-race] [--loc synpf\|slam] [--shadow] [--no-autoconnect] [--sim-dir DIR]` | One-command launcher: base system, Windows simulator, time trials and a live laps/collisions line. Copy it to `~/ws/race.sh`. Setup on a new laptop: [`../docs/SETUP.md`](../docs/SETUP.md). `--rviz` opens `race/autodrive.rviz` (map, scan, raceline, track bounds, poses, controller markers; `RVIZ_CFG` overrides). Connects the simulator by itself (`sim_connect.ps1`); restarts the base system once if the bridge has not opened its port after 60 s (an occasional hang after a stop; stale Fast DDS shared memory is cleaned first). |
| `sim_connect.ps1 [-Ip IP] [-Port 4567]` | Windows: types IP + port into the AutoDRIVE window and clicks its Disconnected/Connected toggle (a real click; the Unity UI ignores posted window messages). Puts the cursor and the focused window back. Only click while NOT connected: the toggle disconnects a live connection. Positions are fractions of the client area, DPI-aware. |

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

### Cartographer mapping (works on the car too: no ground truth needed except for scoring)
| Script | Use |
|---|---|
| `record_mapping_bag.sh TRACK SECONDS` | Record `/scan /odom /early_fusion/odom /tf_static` (+ simulator ground truth and IMU) to `~/ws/bags/TRACK_<time>` (mcap). Start it before `race.sh`. |
| `carto_offline.sh BAG CONFIG.lua OUT [REF.yaml] [ODOM]` | `cartographer_offline_node` (with the final optimization) -> pbstream -> map at 0.05 m -> score. A config test takes ~1 min. `SKIP=40` drops the start of the bag. |
| `map_error.py MAP.yaml REF.yaml [--png]` | Map accuracy: both maps reduced to wall-edge points, aligned (grid search + ICP), then wall distance median/p90/p99/max, % of REF walls matched within 10 cm, and the fitted scale. REF can be the `_gt` map (sim) or **another mapping run** (car: no ground truth; two good runs agree within 0.1 % scale). |
| `carto_to_racemap.py MAP.yaml OUT NAME` | Cartographer grid -> race map (`NAME.png/.yaml`, `pf_map.png`; 255 free, 0 rest): walls at p > 0.55 (the tyre barriers let some beams through), free region connected to the start, small enclosed islands (< 2 m^2) filled. |
| `save_carto_map.sh NAME [OUT]` | Live mapping: `/finish_trajectory` (final optimization, which the global_planner button skips), `/write_state`, export, `carto_to_racemap.py`. Then `gen_raceline.sh NAME OLD`. |
| `carto_shadow_mapping.sh` | Sim test: Cartographer mapping next to a SynPF race, TF on `/carto/tf`. |
| `synth_mapping_bag.py MAP.yaml OUT [--seconds] [--speed] [--odom-scale] [--yaw-scale]` | Mapping bag on **any** occupancy map (e.g. the f1tenth_gym tracks Berlin, Spielberg, Vegas): follow-the-gap driver, exact ray-cast scans (1081 beams, 270 deg, 10 m, 1 cm noise, 40 Hz), `/odom` with scale errors like the AutoDRIVE adapter's, `/gt/odom`. No simulator needed; the map itself is the reference. |
| `slam_toolbox_offline.sh BAG OUT [REF.yaml]` | slam_toolbox (sync mapping, `slam_toolbox_mapping.yaml`) on a bag, same race-map export and score. Works without sudo: `apt-get download ros-jazzy-slam-toolbox` and `dpkg -x` it into `~/ws/debs/root` (the script finds it there). `slam_toolbox_helper.py` turns `/odom` into TF, activates the lifecycle node and saves `/map`. |

Mapping config for the simulator: `stack_master/config/AUTODRIVE/f110_2d.lua`, fed with the adapter's `/odom`
(chosen in `state_estimation_launch.xml`). Findings (three 4-lap compete runs, offline, `_gt` map as reference):
* Upstream `iros_2026_compete`: median 9.7 cm, p90 25.5, max 44, wall coverage 57 %, scale +2.6 %.
* The NUC2 mapping config on the same runs: max up to 169 cm. Its faults: `max_range 6` on a 10 m lidar,
  pose-graph odometry weights 0, matcher prior weights x0.5/x0.4, `published_frame base_link` (two parents
  for base_link in the sim). In the sim the launch also fed it `early_fusion/odom`, whose path is +13 % long
  with +5.5 % yaw vs ground truth (sim EKF, IMU off): fed that, Cartographer folds the map (median 2.2 m).
  Cause, fixed in the AutoDRIVE adapter (`f110_autodrive/autodrive_adapter.py`, sim only): its published speed
  was one step's ds/dt; the bridge delivers in bursts (a short step after a long one), so single-step speeds
  spiked up to 12 m/s and the EKF, which holds the last value, integrated +9..11 %. It now publishes the travel
  over the last 100 ms (`speed_window`). Replaying a recorded run through the sim EKF: distance x1.125 -> x1.009,
  yaw x1.123 -> x1.011 (adapter pose itself: x1.007 / x1.013). Live (675 m, up to 6.5 m/s): x1.021 / x1.015.
* New config (online correlative matching, `num_range_data 140`): race map median 2.7-4.4 cm, p90 5.5-8.6,
  max 12-19, coverage 99 %. Scale within 0.04 % on two runs; one run came out +0.6..0.8 % under every config
  tried (also with ground-truth odometry; lidar ranges checked unbiased) -> map twice and compare the two
  maps with `map_error.py`; if the scales differ by more than 0.3 %, map a third time.
* Live (Cartographer mapping in shadow during a SynPF race, saved with `save_carto_map.sh`): race map
  median 3.9 cm, p90 6.1, max 9, coverage 100 %, scale 0.9998 - same as offline. Raceline generated on it
  (`gen_raceline_dir.sh carto_live_compete iros_2026_compete_gt 0.5`), then 4 laps of SynPF on that map at the
  0.2 cap: 0 collisions, best lap 37.0 s, localization vs ground truth median 6.2 cm, p90 18 cm (on the `_gt`
  map: 4.1 cm median; the difference is roughly the map's own wall error).
* Practice track (one 6-lap recording, vs `iros_2026_gt`): new config median 2.7 cm, p90 4.7, max 10, coverage
  99.9 %, scale +0.4 %; NUC2 config 3.4 / 8.1 / 13 cm, 97 %; slam_toolbox 5.5 / 11.3 / 19 cm, 84 %; upstream
  `iros_2026` 10.1 / 23.6 / 45 cm, 50 %.
  Raceline generated on it (`gen_raceline_dir.sh carto_practice iros_2026_gt 0.5`, map committed as
  `stack_master/maps/carto_practice`; world->map for scoring `259.265 0.3450 -1.4206`). SynPF speed sweep on it,
  caps 0.2-0.6: 0 collisions, localization median 4.2-4.9 cm, p90 8.1-10.1, along-track p90 7.0-9.4, raceline
  median 3.0-3.2 cm, best lap 25.6 s -> 8.5 s, top speed 5.3 m/s, tracking never lost.
* Result files (map scores, wall-error overlays, speed-sweep CSVs): `state_estimation/docs/results/`.
* Speed sweep on the live Cartographer map (`carto_live_compete`, EKF fix in): caps 0.2-0.6, 0 collisions,
  localization median 5.4-6.6 cm, along-track p90 8.2-11.2 cm, top speed 6.5 m/s.
* Other tracks (synthetic bags, `synth_mapping_bag.py`; the map image is the reference): Berlin (~60 m lap,
  3.5 laps at 1.2 m/s) median 3.6 cm, p90 5.9, max 9, coverage 100 % (NUC2 config: max 56 cm). Big tracks with
  long straights are harder: Spielberg (~330 m lap, 3 m/s) median 10 cm, max 85 cm, coverage 34 %; Vegas
  median 7 cm, max 106 cm (NUC2: 53 cm / 335 cm). Loop-closure tuning (sampling ratio, search window, weights)
  made Spielberg worse; driving at 1.5 m/s instead of 3 did not help (median 9.3 cm, max 85 cm). Our tracks are
  small, which is where Cartographer is accurate.
* slam_toolbox 2.8.5 on the same data (defaults except base_link, 9.9 m range): compete runs median 3.3-3.6 cm,
  p90 8.2-13.9, max 13-76 cm, coverage 87-96 %; Berlin 6.6 cm / max 27 / 70 %. Cartographer: 2.7-4.4 cm,
  max 12-19, 99 %. Medians are similar (slam_toolbox lower on 2 of 3 compete runs), but Cartographer has the
  smaller worst spots and finds more walls on every run. slam_toolbox with 0.2 m travel between scans folded the compete maps.
* Checked and rejected: zeroing the scan's `time_increment` (the sim lidar claims a 25 ms sweep) and moving
  the stamp back 20 ms (measured scan lag vs ground truth) - worse or no better; lower odometry weights;
  lower matcher prior weights; 2.5 cm submaps; `miss_probability` 0.495; multi-bag offline runs.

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
