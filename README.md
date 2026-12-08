# State Estimation (AutoDRIVE IROS 2026)

> **Branch `state-estimation/synpf-autodrive-localization`:** this README covers the state estimation work for
> the AutoDRIVE IROS 2026 simulator. It is the same document as [`state_estimation/README.md`](state_estimation/README.md).
> The original ForzaETH race stack README (installation, getting started, citing) is in
> [`README_RACE_STACK.md`](README_RACE_STACK.md).


Everything that tells the car where it is: wheel odometry fusion, localization against a prebuilt map, and
the `car_state` aggregator that the planners and controllers read.

On the AutoDRIVE simulator (IROS 2026) the recommended setup is **SynPF on the `_gt` maps**. With it the car
races both IROS tracks with no collisions and about 4 cm median localization error. Cartographer is still
available and is the default for the real car.

![State Estimation Architecture](./state_estimation/misc/state_estimation_arch.png)
*(The diagram above shows the original Cartographer pipeline. The current AutoDRIVE pipeline is drawn below.)*

## Folder layout

| Path | What |
|---|---|
| `state_estimation/state_estimation/` | ROS 2 package `state_estimation`: main launch file, EKF config, `carstate_node`, the Cartographer initial-pose bridge, and the ground-truth seeder (debug only). Original documentation of the EKF and Cartographer parameters: [`state_estimation/README.md`](state_estimation/state_estimation/README.md). |
| `state_estimation/synpf/` | ROS 2 package `synpf`: particle-filter localization (port of ForzaETH's SynPF plus relocalization). See [`synpf/README.md`](state_estimation/synpf/README.md). |
| `state_estimation/tools/` | Diagnostics and offline map tools (not built: `COLCON_IGNORE`). See [`tools/README.md`](state_estimation/tools/README.md). |
| `state_estimation/docs/` | [`WORK_SUMMARY.md`](state_estimation/docs/WORK_SUMMARY.md): the problems found, how they were fixed and what each fix gained. |
| `state_estimation/misc/` | Architecture image. |

Related files outside `state_estimation/` (they are state-estimation inputs or configs, kept where the repo expects them):

| Path | Role |
|---|---|
| `base_system/simulators/autodrive/f110_autodrive/` | AutoDRIVE adapter: publishes `/scan`, wheel odometry `/odom` and `odom→base_link` from encoders and steering. Wheelbase, wheel radius and steering scale are set in `launch/autodrive_launch.xml`. |
| `supervisor/stack_master/maps/iros_2026_gt`, `iros_2026_compete_gt` | Accurate maps for SynPF (2–3 cm wall error), with racelines regenerated on them. |
| `supervisor/stack_master/config/AUTODRIVE/f110_2d_loc.lua` | Cartographer localization config for the simulator (`map→odom`). |
| `supervisor/stack_master/config/NUC2/slam/f110_2d_loc.lua` | Cartographer localization config for the real car (upstream, unchanged). |
| `supervisor/stack_master/config/mux.yaml` | `safety_stop` mux input (priority 200), used by the localization watchdog and by SynPF while it relocalizes. |

## Current stack (AutoDRIVE, `loc_algorithm:=synpf`)

```
AutoDRIVE simulator ──Socket.IO──► autodrive_bridge ──► f110_autodrive adapter
                                                         ├─ /scan (laser frame)
                                                         ├─ /odom  + TF odom→base_link   (kinematic odometry
                                                         │                               from encoders + steering)
                                                         ▼
                        EKF (robot_localization, 50 Hz: vx + yaw rate from /odom; IMU off)
                                                         │
          map_server (_gt map) ──► SynPF ──► TF map→odom, /localization/health, /localization/status,
                                     │        /safety_stop while relocalizing
                                     ▼
                        carstate_node ──► /car_state/odom, /car_state/pose, frenet state
                                     │        + watchdog: zero speed on /safety_stop if map→base_link
                                     │          is missing or older than 0.5 s
                                     ▼
                        planner / controller (Pure Pursuit) ──► ackermann_mux ──► bridge
```

- **Wheel odometry** (`autodrive_adapter.py`) integrates the raw cumulative encoder travel (radius 0.0588 m)
  with a kinematic bicycle model (wheelbase 0.339 m, midpoint heading). It reads within 0.2–0.6% of the true
  distance.
- **SynPF** (2000 particles, 21 boxed beams, range_libc lookup table, TUM motion model):
  - publishes `map→odom`, so the adapter alone owns `odom→base_link`;
  - relocalizes over the whole track (about 97k candidate poses in about 60 ms), with priors: a window along
    the raceline (8 m behind the last pose after a reset, ±6 m around the start at startup) and headings along
    the race direction;
  - detects simulator checkpoint resets without ground truth: most beams change at once while odometry is
    still (skipped when odometry is stale);
  - learned checkpoints and online odometry-scale learning exist but are **off** (see `synpf_params.yaml` for
    the reasons).
- **Maps**: `_gt` maps were built offline from scans paired with simulator ground truth in practice sessions.
  Nothing reads ground truth at race time. **Check that the IROS rules allow maps made this way**; if not, the
  same builder can take poses from a slow SynPF run instead.

### Run it

```bash
# base system with SynPF on the accurate compete map
ros2 launch stack_master base_system_launch.xml sim:=true sim_type:=autodrive racecar_version:=NUC2 \
    map_name:=iros_2026_compete_gt loc_algorithm:=synpf
# then time trials as usual
ros2 launch stack_master time_trials_launch.xml racecar_version:=NUC2 ctrl_algo:=PP
```

`loc_algorithm` defaults to `slam` (Cartographer). Cartographer needs the original maps (`iros_2026`,
`iros_2026_compete`), because the `_gt` maps have no `.pbstream`.

**Simulator vs real car.** `state_estimation_launch.xml` picks the configs from `sim` / `sim_type`:

| | AutoDRIVE (`sim:=true sim_type:=autodrive`) | Real car |
|---|---|---|
| EKF | `config/ekf_autodrive.yaml` (IMU off, vx + yaw rate, 50 Hz) | `config/ekf.yaml` (upstream: IMU on, 15 Hz); with SynPF: 50 Hz and `publish_tf: true` |
| Cartographer | `stack_master/config/AUTODRIVE/f110_2d_loc.lua` (publishes `map→odom`) | `NUC2/slam/f110_2d_loc.lua` (upstream, publishes `map→base_link`) |
| SynPF | `synpf/config/synpf_params.yaml` (odometry `/odom` from the adapter) | `synpf_params_car.yaml` (odometry `/early_fusion/odom`) |
| `odom→base_link` | AutoDRIVE adapter | EKF, only with `loc_algorithm:=synpf` |

**Shadow mode** (`synpf_shadow:=true` with `loc_algorithm:=slam`; `race.sh --loc slam --shadow` in the simulator):
SynPF runs next to Cartographer with its `/tf`, `/safety_stop` and `/localization/*` moved under `/synpf/`, so it
can't affect the car. Compare the two with [`tools/evaluation/loc_compare.py`](state_estimation/tools/evaluation/loc_compare.py).
**Bag replay** on a laptop: `synpf_replay_launch.xml` (steps in the file). Real-car test plan:
[`docs/REAL_CAR_PLAN.md`](state_estimation/docs/REAL_CAR_PLAN.md).

**Launcher and new machines:** [`state_estimation/tools/race/race.sh`](state_estimation/tools/race/race.sh) starts the base
system, the Windows simulator and time trials in one go (`~/ws/race.sh --compete`). Setting the stack up
on another laptop: [`state_estimation/docs/SETUP.md`](state_estimation/docs/SETUP.md).

**One-time setup per machine:** SynPF needs `range_libc`, which isn't packaged. Run
`state_estimation/synpf/scripts/build_range_libc.sh`. It clones into `~/ws/third_party/range_libc`, patches the
code for Python 3.12 / ROS 2 and installs into user site-packages.

**While racing, don't run `ros2` CLI commands** (`topic echo`, `param get`, …). Each new ROS process triggers
DDS discovery, which can block the bridge's `publish()` for about 330 ms. The bridge runs in lockstep with the
simulator, so the whole simulation stalls with it. Monitor with one long-lived node instead.

### Performance (AutoDRIVE, team speed limit 20%, error vs simulator ground truth)

| | Start (cloned stack, Cartographer) | Now (SynPF, `_gt` maps) |
|---|---|---|
| Practice collisions | ~0.7 per second | **0 in 180 s** |
| Compete collisions | ~1 per second (localization lost, error 4.2 m mean) | **0 in 300 s** |
| Error median / p90 / max, compete | – | **4.2 / 9.5 / 40 cm** |
| Error median / p90, practice | 0.45 m (Cartographer after Phase 1 fixes) | **3.2 / 7.2 cm** |
| Pose jitter beyond odometry, p99 | 20–23 cm | **3–5 cm** |
| Checkpoint resets relocalized correctly | rarely | **all** |

The full history is in [`docs/WORK_SUMMARY.md`](state_estimation/docs/WORK_SUMMARY.md).

## What can be improved

Ordered by expected value:

1. **Simulator time.** The bridge stamps every message with wall time, while the simulator runs at a variable
   real-time factor (0.5–1.0). That is why the IMU is off: integrated gyro heading came out 0.9–1.8× the truth.
   Publishing sim time (`/clock` plus `use_sim_time`) would let the EKF fuse the IMU again and make all rates
   consistent.
2. **Real-car trial.** The configs are split and TF ownership is handled (see "Simulator vs real car"),
   but nothing has run on hardware yet. Follow [`docs/REAL_CAR_PLAN.md`](state_estimation/docs/REAL_CAR_PLAN.md): bag replay, shadow mode,
   slow laps, speed ramp. Check the `vesc.yaml` wheelbase (0.25 m) against the chassis first.
3. **Along-track observability on long straights.** On the compete bottom straight the 10 m lidar sees mostly
   parallel walls, and the estimate can sit up to ±0.28 m off along the track (cross-track stays at 2–3 cm).
   More beams, extra weight on far-wall beams (`lidar_aspect_ratio`), or a health-based speed cap would help.
4. **Kidnap detector at speed (fixed, keep an eye on it).** `check_teleport` used to fire 16–35 times per 100 s
   at `global_limit` 0.5–0.6: one scan interval stays under its absolute "no motion" limits while a fast turn
   shifts many beams. It now also needs the scan to stop fitting the map at the odometry-predicted pose
   (`teleport_max_health` 0.45; real resets score 0.00–0.18, false alarms 0.66–0.97). Result at 0.5: 0 losses,
   15.2 s laps (38 s at 0.2). Above 0.5 the limit is the controller (collisions at 0.6–0.7), not localization.
5. **Make the bridge robust.** Publish from a separate thread or queue, so DDS discovery can't block the
   simulator lockstep.
6. **Map provenance.** If ground-truth-built maps aren't allowed, rebuild them with poses from a slow SynPF run.
   The builder (`state_estimation/tools/map_building/build_gt_map.py`) only needs poses paired with scans.
7. **Online odometry scale.** `odom_scale_online` reads about 1% high (signed travel along the heading over one
   lap). Fix that bias before relying on it to track a load-dependent wheel radius.
8. **Packaging.** Add the `range_libc` build to `.install_utils` and the Dockerfiles.
9. **Tests.** There are no automated tests. The `state_estimation/tools/` scripts give repeatable measurements but need the
   simulator and ground truth.
10. **Startup assumption.** The startup search assumes the car is on the start line, which holds in a race.
    After a mid-track stack restart, the first fix can be wrong until the global comparison or a later reset
    corrects it.
