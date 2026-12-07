# Setting up this stack on a new laptop (Windows + WSL + AutoDRIVE)

These are the steps used to get this branch racing in the AutoDRIVE IROS 2026 simulator. The simulator runs on
Windows; ROS 2 Jazzy runs in WSL. Plan for 1–2 hours, most of it downloads and the build.

**What you need:** Windows 10/11 with WSL 2, about 30 GB free disk, 8 GB RAM or more. A GPU helps the simulator.

## 1. WSL with Ubuntu 24.04 and ROS 2 Jazzy

Jazzy supports only Ubuntu 24.04. In an admin PowerShell:

```powershell
wsl --install -d Ubuntu-24.04
```

Inside Ubuntu, install ROS 2 Jazzy as described on the official page
(<https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>: add the `ros2-apt-source` package),
then:

```bash
sudo apt install -y ros-jazzy-desktop ros-dev-tools
sudo rosdep init; rosdep update
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc && source ~/.bashrc
```

## 2. Clone the branch

The scripts expect the repo at exactly `~/ws/src/race_stack`.

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone -b state-estimation/synpf-autodrive-localization --recurse-submodules \
    https://github.com/alofty25/race_stack_asuf1tenth.git race_stack
cd race_stack
git submodule update --init --recursive
```

"No url found for submodule path `base_system/f110_simulator/...`" warnings are expected: those are stale
duplicates of `base_system/simulators/f110_simulator/`.

The AutoDRIVE devkit's entry in `.gitmodules` is commented out, so the recursive clone skips it. Clone it by
hand at the pinned commit:

```bash
rm -rf base_system/simulators/autodrive/autodrive_devkit
git clone https://github.com/ASUF1tenth/AutoDRIVE-RoboRacer-Sim-Racing.git \
    base_system/simulators/autodrive/autodrive_devkit
git -C base_system/simulators/autodrive/autodrive_devkit checkout 1e135a2
```

## 3. Dependencies and build

```bash
cd ~/ws/src/race_stack
xargs sudo apt-get install -y < .install_utils/linux_req/linux_req.txt
sudo apt-get remove -y python3-kiwisolver
# python_req.txt pins matplotlib~=3.5.1, which has no Python 3.12 wheel: use a patched copy
sed 's/^matplotlib~=3.5.1/matplotlib>=3.8/' .install_utils/python_req.txt > /tmp/req.txt
pip3 install -r /tmp/req.txt --break-system-packages
pip3 install 'quadprog~=0.1.11' --break-system-packages
rosdep install --from-paths ~/ws/src --ignore-src -y --rosdistro jazzy
bash .install_utils/f110_sim_setup.sh
bash .install_utils/gb_opt_setup.sh

# SynPF's ray caster: once per machine (compiled for the local CPU)
bash state_estimation/synpf/scripts/build_range_libc.sh

cd ~/ws && MAKEFLAGS=-j4 colcon build --symlink-install --packages-ignore f110_gym --parallel-workers 4
echo "source ~/ws/install/setup.bash" >> ~/.bashrc
```

With less than 8 GB RAM, use `--parallel-workers 2`. A pip or numpy version error on Python 3.12 may need its
pin relaxed the same way as matplotlib.

## 4. AutoDRIVE simulator (Windows)

From the GitHub release **`2026-iros`** of
[AutoDRIVE-Ecosystem/AutoDRIVE-RoboRacer-Sim-Racing](https://github.com/AutoDRIVE-Ecosystem/AutoDRIVE-RoboRacer-Sim-Racing/releases),
download `autodrive_simulator_practice_windows.zip` and `autodrive_simulator_compete_windows.zip` and extract
them so that these exist:

```
C:\AutoDRIVE\iros2026_practice\autodrive_simulator\AutoDRIVE Simulator.exe
C:\AutoDRIVE\iros2026_compete\autodrive_simulator\AutoDRIVE Simulator.exe
```

Another folder works too: pass it to the launcher with `--sim-dir /mnt/d/whatever` or set `AUTODRIVE_DIR`.

## 5. Launcher

```bash
cp ~/ws/src/race_stack/state_estimation/tools/race/race.sh ~/ws/race.sh
chmod +x ~/ws/race.sh
~/ws/race.sh --compete          # compete track; without --compete: practice track
~/ws/race.sh --help             # all options (--rviz, --no-race, --loc slam, ...)
```

The launcher starts the base system (bridge, adapter, EKF, SynPF, car_state), opens the simulator with this
WSL's IP, waits for the connection, starts time trials and prints laps and collisions. Ctrl+C stops the stack;
the simulator window stays open. Logs are in `~/ws/logs/`.

If the simulator doesn't connect within 30 s, type the IP the launcher prints and port `4567` in the simulator
window and press **Connect**. The WSL IP changes after `wsl --shutdown` or a reboot.

## Things to know

- **Don't run `ros2 topic echo`, `ros2 node list` or other `ros2` CLI commands during a race.** Each new ROS
  process joins DDS discovery, and that blocks the AutoDRIVE bridge (which runs in lockstep with the simulator)
  for about 330 ms. Use RViz or a long-running node instead.
- **Ground-truth tools are for practice only.** Most scripts in `state_estimation/tools/` read the simulator's
  ground truth, which the IROS rules forbid at race time. Nothing in the race stack uses them.
- **Real car:** this branch tunes `state_estimation/config/ekf.yaml` and `NUC2/slam/f110_2d_loc.lua` for the
  simulator, and the real car has no `odom→base_link` publisher for this branch's localizers yet. Read item 2
  of "What can be improved" in [`../README.md`](../README.md) before running it on hardware.
- **Results to expect** and the history of the fixes: [`WORK_SUMMARY.md`](WORK_SUMMARY.md).
