# Complementary Filter Module for PX4: Technical Report

UDC GNC Team, Cairo University UAV Development Centre, 2026

## 1. Goal

Add a custom attitude estimator to the PX4 flight stack, run it in software-in-the-loop (SITL) simulation next to PX4's own EKF2 estimator, and compare the two on the same flights. A minimal C++ module was written first to confirm the module, build and scheduling workflow.

## 2. PX4 background

PX4 runs as a set of modules on NuttX (on hardware) or POSIX (in SITL). Modules either own a task or run as items on a shared work queue, and they exchange data only through **uORB** publish/subscribe topics. IMU data flows from the driver topics into the `sensors` module, which publishes the combined `sensor_combined` topic used by the estimators. EKF2 publishes its attitude estimate on `vehicle_attitude` as a quaternion.

The new filter therefore lives as its own module that subscribes to `sensor_combined` and publishes a new topic, `complementary_filter`, without changing EKF2. Both topics are recorded by the logger, so every flight gives a direct comparison.

## 3. Custom C++ module

`modules/hello_world` is a `px4::ScheduledWorkItem` on the `INS0` work queue, scheduled every 5 s. It is registered with `px4_add_module` in `CMakeLists.txt`, made selectable through `Kconfig`, and enabled with `CONFIG_MODULES_HELLO_WORLD=y` in the SITL board file. Started from the `pxh>` shell in `make px4_sitl gazebo-classic`, it ran as expected (screenshot in the README).

## 4. Complementary filter

### 4.1 Equations

Tilt from the accelerometer, from the specific force (a_x, a_y, a_z) in the body frame:

- φ_a = atan2(−a_y, √(a_x² + a_z²))
- θ_a = atan2(a_x, √(a_y² + a_z²))

Each angle is then updated at every sample:

- φ[k] = α (φ[k−1] + ω_x Δt) + (1 − α) φ_a
- θ[k] = α (θ[k−1] + ω_y Δt) + (1 − α) θ_a

The gyroscope term passes through a high-pass filter and the accelerometer term through a low-pass filter with the same corner, so together they cover all frequencies. The time constant of the blend is

τ = α Δt / (1 − α)

With α = 0.98 and Δt = 0.004 s (250 Hz), τ ≈ 0.20 s.

### 4.2 Simulink implementation

- `CF.slx` runs the filter on simulated sensor signals with added gyro noise, to check its behaviour before deployment.
- `CFvsEkf3.slx` is the deployed model. A uORB Read block takes `sensor_combined`; Δt comes from its `gyro_integral_dt` field (µs, scaled by 10⁻⁶); two Delay blocks hold the previous estimates; a Bus Creator and uORB Write block publish `timestamp`, `phi` and `theta`.

The model was built for the PX4 Host Target with Embedded Coder and the UAV Toolbox Support Package for PX4, which generates the C++ module and builds it into `px4_sitl`.

## 5. Test setup

- PX4 SITL with the Gazebo Classic quadcopter model.
- The filter and EKF2 run at the same time on the same IMU data.
- Five flights of 101 to 174 s with roll and pitch manoeuvres of up to about ±24°.
- Logs exported with `ulog2csv`. The EKF2 quaternion is converted to roll and pitch, and both estimates are aligned on time for comparison (`analysis/compare_cf_ekf2.py`, `analysis/plot_compare.m`).

## 6. Results

RMSE of the filter against EKF2, in degrees. "Level" covers the samples where EKF2 reads less than 1° in both roll and pitch.

| Run | Duration (s) | Roll, whole flight | Pitch, whole flight | Roll, level | Pitch, level |
|---|---|---|---|---|---|
| 06_10_25 | 116 | 1.95 | 4.11 | 0.46 | 0.58 |
| 07_17_33 | 107 | 2.75 | 4.58 | 0.32 | 0.56 |
| 07_25_34 | 101 | 2.14 | 1.81 | 0.12 | 0.20 |
| 07_31_00 | 174 | 2.31 | 3.61 | 0.26 | 0.44 |
| 07_53_14 | 114 | 2.93 | 4.72 | 0.37 | 0.62 |

The filter output was logged at a steady 250 Hz in every run.

![Whole flight](../media/cf_vs_ekf2.png)

![One manoeuvre](../media/cf_vs_ekf2_zoom.png)

## 7. Discussion

In level flight and hover the filter agrees with EKF2 to within about half a degree, with no visible drift over flights of up to three minutes: the accelerometer correction keeps the gyro integration anchored.

During manoeuvres the filter reacts at the same moment as EKF2 but shows smaller peak angles, and then returns towards zero sooner. This follows from two things:

1. **The short time constant.** With τ ≈ 0.2 s, the accelerometer term dominates after a fraction of a second, so the gyro's short-term accuracy is only used briefly.
2. **What a multirotor's accelerometer measures.** In accelerating flight the accelerometer reads the thrust direction, which stays close to the body z-axis, rather than gravity. The accelerometer tilt φ_a, θ_a therefore stays near zero while the vehicle is actually tilted, and the filter is pulled towards it.

EKF2 does not have this limitation because it also fuses GPS velocity and estimates the vehicle's acceleration. This is the main reason an EKF is used as the primary estimator on PX4, while a complementary filter remains a light, simple alternative.

## 8. Next steps

- Increase α towards 0.995 to 0.998 (τ ≈ 0.8 to 2 s) and repeat the five flights to find the best value.
- Weight the accelerometer correction by how close |a| is to g, so it is trusted less during acceleration.
- Run the deployed module on a Pixhawk flight controller, processor-in-the-loop or hardware-in-the-loop.
