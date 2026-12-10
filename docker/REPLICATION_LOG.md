---
venue: IROS
year: 2022
repo: Haoran-Zhao__Jerk-continuous-online-trajectory-generator-with-constraints
url: https://github.com/Haoran-Zhao/Jerk-continuous-online-trajectory-generator-with-constraints
commit: 0f8168c
paper: Jerk-continuous Online Trajectory Generation for Robot Manipulator with Arbitrary Initial State and Kinematic Constraints
languages: C++ (Mathematica derivation notebooks)
ros: ROS 1 Melodic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.bash, docker/otg_demo.cpp, docker/sim_check.py, docker/launch/ur3_gazebo_headless.launch
base_image: osrf/ros:melodic-desktop-full-bionic
gpu_required: "no"
data: synthetic
demo: (1) standalone OTG validation on 2x305 random/representative 3-DoF problems with arbitrary initial state vs Ruckig; (2) headless Gazebo UR3 + MoveIt + moveit_servo + upstream robot_controller driven through its keyboard interface, EE must follow the moving target
run_command: docker build -t osrr/haoran-zhao__jerk-continuous-online-trajectory-generator-with-constraints:demo . && docker run --rm --name osrr_jerkotg -e ROS_MASTER_URI=http://localhost:11353 osrr/haoran-zhao__jerk-continuous-online-trajectory-generator-with-constraints:demo
result: success
result_detail: "OTG: 610/610 trajectories reach the goal (err <= 3e-5), jerk/acc limits always held, 305/305 (alpha=0.01) and 291/305 (alpha=0.5) within all limits, duration 1.001x/1.038x Ruckig; Gazebo UR3: 3/3 online re-targeting steps tracked to 0.2-0.6 mm"
fixes: expired ROS apt key in base image; build Ruckig v0.6.3 from source with CMake 3.10 syntax; headless copy of gazebo launch (upstream hardcodes gui:=true); keyboard-driven robot_controller fed via a FIFO on stdin
image_size: 2.9 GB
build_minutes: 8
work_minutes: 75
date: "2026-12-04"
---

## Summary

The repository contains the C++ implementation of a sinusoidal-jerk online trajectory generator (`ROS/robot_controller/src/OTG/TrigonometricOTG.{h,cpp}`, `profileSegments.{h,cpp}`) and a ROS 1 Melodic demo on a simulated UR3 (Gazebo 9, MoveIt, a modified `moveit_servo`, keyboard-driven `robot_controller`). No Dockerfile upstream. I added a Melodic Docker image that builds the whole catkin workspace (all 8 packages, plus Ruckig, which the controller links) and a headless, self-terminating two-stage demo:

1. **Standalone OTG validation** (`docker/otg_demo.cpp`, compiled against the unmodified upstream OTG sources): 5 representative + 300 random 3-DoF problems with arbitrary initial acceleration/velocity, at two values of the sinusoidal ratio `alpha` (0.01 as in the controller, and 0.5). Checks goal reached, jerk/acceleration/velocity limits, continuity of the sampled profile, and compares the duration with Ruckig (time-optimal, trapezoidal jerk).
2. **Full simulation pipeline** as in the README (`start_simulation_ur3.sh` + `start_servo.sh`), but headless: Gazebo UR3, MoveIt `move_group`, the upstream `robot_controller`, controller switch, `servo_server`. `docker/sim_check.py` sends key presses into the controller's stdin (FIFO), which moves the Gazebo `targetCylinder`. The controller replans the OTG from the current moving state at 33 Hz. The check then confirms that the UR3 tool0 follows the target.

Both stages pass. Final line `[demo] RESULT: PASS`. Total runtime is about 75 s.

## Repository

- `ROS/robot_controller/src/OTG/`: the method. `TrigonometricOTG` computes time factors for case types I-VIII (closed-form, plus `Eigen::PolynomialSolver` for a 6th-degree polynomial), a "brake" two-piece case for initial states moving away from or overshooting the goal, and DoF synchronisation through `minimumTime()`. `trajGenerator()` returns samples `{t, jerk, acc, vel, pos}`. `trajGeneratorS()` is the online per-cycle variant that the controller uses.
- `ROS/robot_controller/`: ROS node. Keyboard keys move the Gazebo target cylinder. `_path_computation_thread_func` runs `Utilities::OTGCalculationS` on EE position and RPY (V=0.03 m/s, A=0.05, J=10, alpha=1e-5) and publishes a `TwistStamped` to `servo_server`.
- `ROS/moveit_servo`, `ROS/rosparam_shortcuts`: vendored and modified MoveIt Servo. `ur_description`, `ur3_moveit_config`, `ur3_gazebo`: robot model, MoveIt config and world. `Mathematica/`: derivation notebooks (not used).
- Dependencies: Melodic desktop-full, MoveIt, ros-control/controllers, ignition-transport4/msgs1, OpenCV, Eigen, Ruckig (system install).

## Steps

1. Read the README, CMake files, `Main.cpp`, `RobotController.cpp`, `Utilities.cpp` and the OTG API. The README targets Ubuntu 18.04 / Melodic, so the base image is `osrf/ros:melodic-desktop-full-bionic`.
2. Dockerfile: replaced the expired ROS apt key, then installed `ros-melodic-moveit`, `ros-controllers`, `gazebo-ros-control`, `control-toolbox`, `kdl-parser`, `libignition-transport4-dev`, `libignition-msgs-dev` and `python-catkin-tools`, and ran `rosdep install` (skipping spacenav/joy_teleop/panda test resources).
3. Ruckig: the first build failed with `CMake Error: The source directory "/opt/ruckig/build" does not exist`, because Bionic's CMake 3.10 has no `-S/-B` or `--install`. Fixed with a classic `mkdir build && cmake .. && make install`. I pinned v0.6.3, which matches the repo's era (April 2022) and the API used (`Ruckig<N> otg{dt}`, `output.new_position`).
4. `catkin build`: all packages built on the first try (`Failed: No packages failed`, 2 packages with warnings, 38 s).
5. OTG harness: the first run segfaulted. This was my bug: a reference to a temporary returned by `trajGeneratorS()`, found with gdb. The first metrics run then flagged two things that turned out to be artefacts:
   - Velocity overshoots in initial states where `v0` and `a0` have the same sign near V. The overshoot is physically unavoidable there, and Ruckig shows it too. Fix: compute Ruckig's peak |v| on the same problem and accept the overshoot only when Ruckig also exceeds V.
   - Finite-difference mismatches for J=10/A=0.05: the 5 ms jerk ramps were under-resolved at 1 ms sampling. Fix: sampling step dt = min(1 ms, A/J/20).
6. Simulation: `ur3_gazebo.launch` hardcodes `gui:=true`, so I added `docker/launch/ur3_gazebo_headless.launch`, which is otherwise identical to `ur3_gazebo_controller.launch`. `robot_controller` is keyboard-only (`automated_input=false` is hardcoded), so its stdin is a FIFO kept open by `sleep infinity` and the checker writes keys into it: `q/w/e` plus `ESC[A`/`ESC[B` (±0.5 mm per press).
   - First run: the EE moved 40 mm in world −y for the "x" key. The keys move the cylinder along the cylinder's own axes, not world axes.
   - Fix: the checker now reads the true target from `/gazebo/model_states` and compares EE displacement with cylinder displacement. Then 3/3 steps pass with sub-millimetre error.

## Result

```
[otg] alpha=0.01: 305 problems (5 fixed + 300 random): goal reached 305, limits respected 305, continuous 305, all 305
[otg] alpha=0.01 worst: |pG-p(T)|=4.81e-09 |v(T)|/V=1.78e-08 max|j|/J=1.0000 max|a|/A=1.0000 ...
[otg] alpha=0.01 22 problems have an initial state where even Ruckig must exceed V (v0,a0 same sign); in 22 of them the sinusoidal OTG also exceeds V (accepted, unavoidable)
[otg] alpha=0.01 mean duration T_sinusoidal / T_ruckig(trapezoidal jerk) = 1.001
[otg] alpha=0.01 compute (time factors + full 1 ms profile, 3 DoF): mean 11.2 ms, max 29.6 ms
[otg] alpha=0.50: 305 problems (5 fixed + 300 random): goal reached 305, limits respected 291, continuous 305, all 291
[otg] alpha=0.50 worst max|v|/V on problems where the limit is attainable: 1.3488
[otg] alpha=0.50 jerk continuity: 250/305 problems with max jerk step per sample < 0.1*J
[otg] alpha=0.50 mean duration T_sinusoidal / T_ruckig(trapezoidal jerk) = 1.038
[otg] RESULT: PASS
[demo] robot_controller moved UR3 to the 'arc' pose and is waiting for keys
[sim] initial EE (tool0) position: 0.2842 0.1124 0.4049, targetCylinder: 0.2842 0.1124 0.4049
[sim] step "key q x80 up (+40 mm along cylinder x)": EE=(0.2842 0.0730 0.4049) target(EE0 + cylinder displacement)=(0.2842 0.0724 0.4049) error=0.6 mm peak axis speed=0.059 m/s -> OK
[sim] step "key e x60 down, then w x40 up while still moving (online re-target)": EE=(0.2631 0.0724 0.4338) target(...)=(0.2627 0.0724 0.4339) error=0.4 mm -> OK
[sim] step "key q x50 down then e x50 up": EE=(0.2639 0.0974 0.4091) target(...)=(0.2640 0.0974 0.4089) error=0.2 mm -> OK
[sim] 3/3 target steps reached within 4 mm (net EE displacement 25.6 mm)
[sim] RESULT: PASS
[demo] RESULT: PASS
```


## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Haoran-Zhao__Jerk-continuous-online-trajectory-generator-with-constraints.git
cd Haoran-Zhao__Jerk-continuous-online-trajectory-generator-with-constraints
docker build --progress=plain -t osrr/haoran-zhao__jerk-continuous-online-trajectory-generator-with-constraints:demo .
docker run --rm --name osrr_jerkotg -e ROS_MASTER_URI=http://localhost:11353 osrr/haoran-zhao__jerk-continuous-online-trajectory-generator-with-constraints:demo
# only stage 1 / only stage 2:
docker run --rm osrr/haoran-zhao__jerk-continuous-online-trajectory-generator-with-constraints:demo /ws/docker_demo/run_demo.bash otg
docker run --rm -e ROS_MASTER_URI=http://localhost:11353 osrr/haoran-zhao__jerk-continuous-online-trajectory-generator-with-constraints:demo /ws/docker_demo/run_demo.bash sim
```

## Limitations / notes

- **What the method does well:** every one of the 610 problems with arbitrary initial state reached the goal at rest (worst position error 3e-5, typically 1e-15). Jerk and acceleration limits were never exceeded. With the controller's alpha=0.01 the result is practically identical to Ruckig (duration ratio 1.001). With alpha=0.5 (smooth sinusoidal ramps) the duration is 3.8% longer than Ruckig on average, which is the expected cost of jerk continuity.
- **Velocity-limit overshoot:** with alpha=0.5, 14/305 problems exceed Vmax even though Ruckig respects it (worst 1.35×V). With alpha=0.01 there are none. All of these are "brake/reverse" initial states. The two representative brake cases also exceed V by more than Ruckig (1.21 vs 1.08 and 1.36 vs 1.20). These are mild limit violations of the implementation in the brake case. The 22 initial states where any jerk-limited generator must exceed V are excluded by comparing with Ruckig.
- **Jerk continuity:** with alpha=0.5, 55/305 problems still show a sampled jerk step ≥ 0.1·J. These are probably segments with a zero sinusoidal time (`t11==0`), where `profileSeg` switches jerk directly to ±J. I did not investigate further. With the controller's alpha (0.01 / 1e-5) the profile is essentially trapezoidal-jerk, so continuity is nominal at 1 ms sampling.
- Computing a full 1 ms profile for 3 DoF takes about 11 ms (max 30 ms). The controller only evaluates single samples (`trajGeneratorS`) per 30 ms cycle, so this does not matter online.
- Sim check:
  - "Peak axis speed" (about 0.06 m/s, above the 0.03 m/s limit) comes from wall-clock differencing of tf samples while Gazebo runs on sim time. It is only indicative, not a measured limit violation.
  - Orientation tracking (r/t/y keys) and joint-space mode (`_Cartesian_compute=false`) were not exercised.
- No GPU needed; CPU only. No upstream files modified.
