# PX4 X500 Flight Control Benchmark

## Software-in-the-loop results

All four controllers completed both 3D courses in Gazebo. **All 32 simulated flights passed** the tracking and flight-log checks. Each flight used PX4 for takeoff, attitude and body-rate control, motor allocation, and landing. We changed the outer-loop tracking controller and kept the minimum-snap reference fixed within each course.

With the **Gazebo clock**, INDI recorded the lowest mean 95th-percentile position error across both courses (**21.41 cm**). NMPC tracked the longer LSY course most accurately by the same metric (**27.33 cm**). The table covers 16 flights, two per controller on each course. Each column averages per-flight measurements.

| Controller | Passed | High–low gates P95 (cm) | LSY P95 (cm) | Overall P95 (cm) | Position RMSE (cm) | Compute P95 (µs) |
|---|---:|---:|---:|---:|---:|---:|
| PID + feedforward | 4/4 | 21.26 | 30.83 | 26.05 | 14.80 | 55.4 |
| NMPC | 4/4 | 20.74 | **27.33** | 24.04 | 16.92 | 239.9 |
| INDI | 4/4 | **14.66** | 28.16 | **21.41** | **13.01** | **53.9** |
| GP-NMPC | 4/4 | 17.88 | 29.10 | 23.49 | 16.08 | 245.0 |

Adding a learned drag residual to NMPC reduced mean P95 error by **2.87 cm** on the high–low course and increased it by **1.77 cm** on LSY. With two repeats per course and clock configuration, the results support a comparison of these runs. They do not establish a general advantage for any controller.

[All 32 flights](results.csv) · [Results by course and clock](summary.csv) · [Scoring code](score.py) · [PX4 log checks](audit.py)

## Simulation overview

How accurately can four controllers follow a time-indexed trajectory through gates at different heights? How much computation does each update require? The experiment uses a single X500 in each isolated simulation. The controller receives PX4 state estimates. Gazebo provides the simulation clock and an independent record of the aircraft's position for scoring.

![Side view of the high and low gates and top view of the LSY circuit, comparing the reference and measured INDI trajectory](docs/courses.png)

The plots show one INDI flight per course from the final batch. The LSY route crosses gate 2 twice. The two projections show different parts of the motion, so the tables report the full **3D** error.

| Course | Gate order | Path length | Tracking time | Peak reference speed | Peak reference acceleration |
|---|---|---:|---:|---:|---:|
| High–low gates | 1 → 2 | 14.60 m | 20.68 s | 1.44 m/s | 0.98 m/s² |
| LSY circuit | 1 → 2 → 3 → 4 → 2 | 65.46 m | 46.30 s | 3.28 m/s | 3.12 m/s² |

Both courses use seventh-degree polynomial segments and a fixed eastward heading. We scaled the original waypoint geometry by 5 and segment durations by 1.10. The reference supplies position, velocity, and acceleration every 20 ms and ends with a one-second hold. The controllers and the scorer use the same time schedule, so falling behind the reference contributes to the measured error.

[Reference generation](prepare.py) · [Course geometry](world.py) · [Trajectory statistics](out/setup.json) · [Figure source](docs/plot_courses.py)

## Experimental design

A ROS 2 node commands takeoff and hover in position mode. During the scored segment, it switches to Offboard attitude control and publishes an attitude quaternion and normalized collective thrust through `VehicleAttitudeSetpoint`. PX4 retains its estimator, attitude and rate loops, and control allocation. After tracking, PX4 lands and disarms.

| Controller | Implementation |
|---|---|
| PID | Position and velocity error feedback, integral action, reference acceleration and linear drag feedforward |
| NMPC | A nonlinear model of translation, attitude response and thrust lag, optimized with projected iterative LQR |
| INDI | Incremental nonlinear dynamic inversion using filtered acceleration estimates and a model of previously applied thrust |
| GP-NMPC | The same NMPC solver and weights, with a Gaussian process residual added to the predicted acceleration |

Both predictive controllers use a **0.60 s horizon** with 30 steps, a warm start, and at most two backward passes per update. The three axis-specific Gaussian processes were fitted to synthetic drag measurements and frozen before evaluation. The flight records were held out of training.

[C++ controllers](model.hpp) · [C++ adapter](bridge.cpp) · [ROS 2 flight node](fly.py) · [Synthetic identification samples](out/id.csv)

### Scoring and flight verification

Position error is the Euclidean distance between the Gazebo model origin and the reference at the same simulation time. The scorer interpolates the reference at each recorded Gazebo timestamp. Only the external tracking segment contributes to error statistics.

A passing flight must cross the gates in order, maintain at least **0.50 m** of sampled center clearance, keep peak error below **0.75 m**, and finish within **0.25 m** of the endpoint. The scorer also checks trajectory coverage, command gaps below 160 ms, Offboard mode, landing, and disarming. Clearance uses the model origin and excludes the rotor envelope.

The ULog audit checks the inner-loop control flags, arming state, failsafe state, and all four motor outputs. It excludes the first and last 0.5 s of tracking from the mode checks to allow for transitions. The repository includes the extracted measurements, audit records and ULog hashes. Raw ULog binaries are kept separately.

[Example commands](runs/runB/lsy_INDI/commands.csv) · [Gazebo ground truth](runs/runB/lsy_INDI/truth.csv) · [Aligned trajectory](runs/runB/lsy_INDI/track.csv) · [Flight audit](runs/runB/audit.csv)

### Clock synchronization and limitations

The first 16 flights used the DDS agent's clock conversion. PX4 logged **24 time synchronization resets**. The final 16 used Gazebo simulation time directly for outgoing timestamps. This configuration recorded **zero resets**, zero ULog dropouts and a maximum command interval of **40 ms**. It is the default for new runs.

| Clock configuration | Flights | PID P95 (cm) | NMPC P95 (cm) | INDI P95 (cm) | GP-NMPC P95 (cm) |
|---|---:|---:|---:|---:|---:|
| DDS agent | 16 | 23.08 | 21.33 | 23.04 | 20.20 |
| Gazebo | 16 | 26.05 | 24.04 | 21.41 | 23.49 |
| Combined | 32 | 24.56 | 22.68 | 22.22 | 21.84 |

Pooling both clock configurations changes the ranking. GP-NMPC has the lowest combined mean P95, while INDI leads under the final configuration. The trials were run in sequence, so differences between batches cannot be attributed to the clock alone.

Compute time measures the host-side call from Python into C++. It excludes ROS transport, PX4 scheduling and motor response. The benchmark covers nominal simulation conditions. Hardware flight, embedded timing, wind disturbances, payload changes and injected latency remain untested in this PX4 campaign.

## Reproduction

### Replay the recorded flights

Clone the repository and open [index.html](index.html) locally in a browser. The offline viewer includes all 32 tracking segments and uses Chinese interface labels. Choose a course, trial and controller, then click the timeline to compare tracking errors. Replay runs at 10 Hz. The metrics use the original Gazebo samples.

```bash
git clone https://github.com/yxy12102415/PX4-X500-Control-Benchmark.git
cd PX4-X500-Control-Benchmark
xdg-open index.html
```

### Run a new batch

The tested host used Ubuntu 22.04 x86-64 and Docker. The Ubuntu 24.04 container uses ROS 2 Jazzy, Gazebo Harmonic 8.9.0, [PX4 v1.16.2](https://github.com/PX4/PX4-Autopilot/tree/v1.16.2), [px4_msgs](https://github.com/PX4/px4_msgs/tree/392e831c1f659429ca83902e66820d7094591410) and [Micro XRCE-DDS Agent 2.4.3](https://github.com/eProsima/Micro-XRCE-DDS-Agent/tree/v2.4.3).

**Build prerequisite.** The default [installer](install.sh) references a Duke course image that may require registry access. To use another image, set `BASE_IMAGE` to a compatible Ubuntu 24.04 image with ROS 2 Jazzy, colcon, Gazebo Harmonic development libraries and Python transport bindings, Eigen, NumPy and SciPy. A clean build with an alternative image has not been verified.

```bash
bash install.sh
bash reproduce.sh
```

Each call to `reproduce.sh` runs eight flights, four controllers on each course, and prints the path to a new report under `runs/`. Each simulation uses a separate container with loopback networking only. Run the following commands to repeat both clock configurations twice.

```bash
X500_GZ_TIME=0 bash reproduce.sh
X500_GZ_TIME=0 bash reproduce.sh
X500_GZ_TIME=1 bash reproduce.sh
X500_GZ_TIME=1 bash reproduce.sh
```

[Container dependencies](Dockerfile) · [Rebuild controllers and worlds](compile.sh) · [Batch launcher](batch.sh) · [LSY license](inputs/LSY-LICENSE) · [PX4 Gazebo license](PX4-GAZEBO-LICENSE) · [Related F1TENTH comparison](https://github.com/yxy12102415/F1Tenth-PnC-Comparison)
