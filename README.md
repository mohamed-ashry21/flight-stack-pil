# PX4 Custom Modules: Complementary Filter in SITL

Adding custom modules to the **PX4 Autopilot** flight stack and testing them in software-in-the-loop (SITL) simulation with Gazebo. The main module is an attitude **complementary filter** designed in Simulink, turned into C++ with Embedded Coder and run inside PX4 next to the stock EKF2 estimator, so the two can be compared on the same flights.

UDC GNC Team, Cairo University UAV Development Centre, 2026.

![Complementary filter vs EKF2](media/cf_vs_ekf2.png)

## What I did

- **Studied the PX4 architecture:** the NuttX/POSIX task model, work queues, uORB messaging and the IMU data path from driver to estimator. These notes are in the [PX4 architecture guide](docs/PX4_Architecture_Guide.pdf).
- **Wrote a C++ work-queue module** (`hello_world`), registered it with the build system and ran it in SITL.
- **Designed a complementary filter in Simulink** that estimates roll and pitch from the gyroscope and accelerometer. It reads `sensor_combined` over uORB at 250 Hz and publishes a custom `complementary_filter` topic.
- **Deployed it into PX4 SITL** with the UAV Toolbox Support Package for PX4, flew the simulated quadcopter, and compared the filter against EKF2 from the flight logs.

## How it fits into PX4

![Architecture](media/architecture.png)

## The filter

![Complementary filter](media/cf_block_diagram.png)

The gyroscope is accurate over short times but drifts; the accelerometer gives an absolute tilt but is noisy and disturbed by acceleration. The filter blends the two:

φ[k] = α (φ[k−1] + ω·Δt) + (1 − α) φ_accel, with α = 0.98 at 250 Hz

## Results

Five SITL flights of 100 to 175 s each, with the filter running at 250 Hz alongside EKF2:

| | Roll | Pitch |
|---|---|---|
| Agreement with EKF2 while level (RMSE) | 0.1 to 0.5° | 0.2 to 0.6° |
| Agreement over the whole flight (RMSE) | 2.0 to 2.9° | 1.8 to 4.7° |

![Single manoeuvre](media/cf_vs_ekf2_zoom.png)

The filter matches EKF2 closely in steady flight and responds at the start of every manoeuvre, but it shows smaller peak angles. With α = 0.98 at 250 Hz its time constant is about 0.2 s, so the accelerometer correction takes over quickly. In manoeuvring flight a multirotor's accelerometer measures mostly thrust rather than gravity, so its tilt reading stays near zero. EKF2 avoids this by also fusing GPS velocity. A larger α (for example 0.995 to 0.998, a time constant of 0.8 to 2 s) is the next tuning step. More detail is in the [technical report](docs/Technical_Report.md).

## Custom module in SITL

![hello_world module running in PX4 SITL](media/hello_world_sitl.png)

A minimal C++ module on the PX4 work queue, printing every 5 seconds. Build steps: [modules/hello_world](modules/hello_world).

## Repository structure

```
modules/hello_world/   # C++ work-queue module, CMake and Kconfig files
simulink/              # filter test model (CF.slx) and the PX4 deployment model (CFvsEkf3.slx)
logs/                  # five SITL flights: filter output and EKF2 attitude (CSV)
analysis/              # MATLAB and Python scripts comparing the filter with EKF2
media/                 # figures
docs/                  # technical report and PX4 architecture guide
```

## Tools

PX4 Autopilot · Gazebo Classic · C++ · MATLAB / Simulink · Embedded Coder · UAV Toolbox Support Package for PX4 · Python
