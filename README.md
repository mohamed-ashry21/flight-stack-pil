# PX4 Flight Stack Modification: Complementary Filter Module

Developing, integrating and validating a **complementary-filter attitude estimator** inside the **PX4 Autopilot** flight stack. The filter is designed and tested in Simulink, turned into a PX4 module with Embedded Coder, run in software-in-the-loop (SITL) simulation next to PX4's EKF2, and streamed over MAVLink to a companion computer.

UDC GNC Team, Cairo University UAV Development Centre, 2026.

![Roll: complementary filter vs EKF2](media/task4_px4/ekf_roll_comparison.png)

## Project at a glance

| Task | Deliverable |
|---|---|
| 1 | PX4 SITL, Gazebo and QGroundControl setup |
| 2 | PX4 architecture analysis and module insertion point |
| 3 | Complementary-filter design, Simulink simulation and code generation |
| 4 | PX4/Simulink implementation and comparison with EKF2 |
| 5 | Companion-computer integration over MAVLink |

![System architecture](media/architecture.png)

## 1. Simulation environment

PX4 SITL with the Gazebo X500 quadcopter on Ubuntu (WSL2), with QGroundControl running inside Ubuntu as well, which avoids connection problems between a Windows ground station and SITL in WSL.

![SITL with Gazebo and QGroundControl](media/task1_setup/sitl_qgc_gazebo.png)

## 2. PX4 architecture

Mapped the flight stack from the IMU driver through uORB, the `sensors` module and EKF2 to the controllers and actuators. The filter fits in as its own module: it subscribes to `sensor_combined` and publishes a new `complementary_filter` topic, leaving EKF2 untouched.

![PX4 module flow](media/task2_architecture/px4_module_flow.png)

## 3. Filter design and simulation

The gyroscope is trusted over short times and the accelerometer over long times:

θ̂ = τ θ̂_gyro + (1 − τ) θ̂_acc  (the same for roll), sampled at 0.004 s

The Simulink model was tested with noisy simulated sensors (accelerometer noise power 10⁻⁴, gyro 10⁻⁵) at τ = 0.98 and τ = 0.5, in a static test and a constant roll-rate test (0.02 rad/s):

![Constant roll-rate test](media/task3_filter/unit_test_roll_rate.png)

| | τ = 0.5 | τ = 0.98 |
|---|---|---|
| Noise | High | Low |
| Drift correction | Fast | Slow |
| Accelerometer / gyro weight | 50% / 50% | 2% / 98% |

The gyro-only estimate drifts away over time; the accelerometer term bounds that drift. τ = 0.98 was selected.

## 4. PX4 implementation and EKF2 comparison

The deployed model reads `sensor_combined` with a uORB Read block, runs the filter and publishes `complementary_filter` (θ, φ) with a uORB Write block. It was generated with Embedded Coder and the UAV Toolbox Support Package for PX4 (PX4 Host Target, `ert.tlc`, C++, nonreusable function, 0.004 s) and built into PX4 v1.14 SITL.

![Final PX4 Simulink model](media/task4_px4/px4_model_sensor_combined.png)

![Pitch: complementary filter vs EKF2](media/task4_px4/ekf_pitch_comparison.png)

Across five logged flights, the filter agrees with EKF2 to within about **0.5°** while the vehicle is level. During manoeuvres it shows smaller peak angles: with τ = 0.98 at 250 Hz its time constant is about 0.2 s, and a multirotor's accelerometer measures mostly thrust rather than gravity while it accelerates. EKF2 also fuses GPS velocity, which is why it holds the full angle.

## 5. Companion computer over MAVLink

A custom PX4 MAVLink stream, `ComplementaryFilter.hpp`, packs each `complementary_filter` sample into a standard `DEBUG_FLOAT_ARRAY` message (name `CFA`, data[0] = θ, data[1] = φ). It is sent over UDP port 14556 to a Python program (`mav.py`, pymavlink) on Windows that stands in for a companion computer such as a Raspberry Pi.

![Companion architecture](media/task5_companion/companion_architecture.png)

![Companion computer receiving the filter angles](media/task5_companion/companion_output.png)

The full path works end to end: Simulink filter → PX4 uORB → MAVLink stream → UDP → companion computer.

## Repository structure

```
simulink/              # filter test model (CF.slx) and the PX4 deployment model (CFvsEkf3.slx)
logs/                  # five SITL flights: filter output and EKF2 attitude (CSV)
analysis/              # MATLAB and Python scripts comparing the filter with EKF2
modules/hello_world/   # a first C++ work-queue module, used to learn the PX4 module workflow
media/                 # screenshots and figures, by task
docs/                  # technical report and PX4 architecture guide
```

Full write-up, setup steps and results: [docs/Technical_Report.md](docs/Technical_Report.md)

## Tools

PX4 Autopilot v1.14 · Gazebo · jMAVSim · QGroundControl · WSL2 / Ubuntu 22.04 · MATLAB / Simulink · Embedded Coder · UAV Toolbox Support Package for PX4 · C++ · MAVLink · Python (pymavlink)
