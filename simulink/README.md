# Simulink models

| File | Purpose |
|---|---|
| `CF.slx` | Complementary filter on its own, fed by simulated sensors with added gyro noise, for testing before deployment |
| `CFvsEkf3.slx` | The model deployed into PX4: reads `sensor_combined` over uORB, runs the filter and publishes the `complementary_filter` topic (φ, θ) |
| `complementary_filter.m` | Filter parameters: `tau` (the blend factor α = 0.98) and the sample time `Ts` = 0.004 s (250 Hz) |

## Deploying to PX4 SITL

Requires MATLAB, Simulink, Embedded Coder and the **UAV Toolbox Support Package for PX4 Autopilots**, set up for the PX4 Host Target.

1. Run `complementary_filter.m` to load the parameters.
2. Open `CFvsEkf3.slx`. The `complementary_filter` uORB message must exist in your PX4 tree (`msg/complementary_filter.msg` with `timestamp`, `theta` and `phi`).
3. Build and deploy to the PX4 Host Target. Embedded Coder generates the C++ module and builds it into `px4_sitl`.
4. Fly in Gazebo and export the log with `ulog2csv`; the `complementary_filter` and `vehicle_attitude` CSVs go into [`../logs`](../logs).

Generated code (`*_ert_rtw/`, `slprj/`) is not stored; Simulink regenerates it on every build.
