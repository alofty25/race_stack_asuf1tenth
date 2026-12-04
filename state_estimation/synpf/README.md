# synpf

ROS 2 Jazzy port of [SynPF](https://github.com/ForzaETH/particle_filter) (ForzaETH, MIT licence;
Lim et al., DATE 2024, arXiv:2401.07658) for the AutoDRIVE IROS 2026 stack, plus:

- publishes `map->odom` (the AutoDRIVE adapter owns `odom->base_link`);
- global relocalization at start-up and after checkpoint resets (no ground truth used);
- `/localization/health` (share of lidar beams agreeing with the map) and `/localization/status`;
- zero speed on `/safety_stop` while relocalizing (at most `reloc_max_stop_s`).

Select it with `loc_algorithm:=synpf` on `base_system_launch.xml`, with a `_gt` map
(e.g. `map_name:=iros_2026_compete_gt`). Needs `range_libc`: run `scripts/build_range_libc.sh` once per machine.

Parameters and the reasons for each non-default value are in `config/synpf_params.yaml`. Overview of the whole
state estimation stack: [`../README.md`](../README.md).
