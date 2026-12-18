# Simulink models

| File | Purpose |
|---|---|
| `CF.slx` | Task 3: the filter on its own, with accelerometer and gyroscope subsystems and added sensor noise, used for the static and constant roll-rate tests |
| `CFvsEkf3.slx` | Task 4: the model deployed into PX4. Reads `sensor_combined` over uORB, runs the filter and publishes the `complementary_filter` topic (θ, φ) |
| `complementary_filter.m` | Parameters: `tau` = 0.98 and the sample time `Ts` = 0.004 s (250 Hz) |

## Deploying to PX4 SITL

Requires MATLAB, Simulink, Embedded Coder and the **UAV Toolbox Support Package for PX4 Autopilots**, on Ubuntu 22.04 (WSL) with PX4 v1.14.4. In the support package's hardware setup, leave *Disable multi-copter and fixed-wing controller modules* unchecked.

1. Run `complementary_filter.m` to load the parameters.
2. Add `msg/complementary_filter.msg` to the PX4 tree with the fields `timestamp`, `theta` and `phi`.
3. Open `CFvsEkf3.slx` and check the code-generation settings: `ert.tlc`, C++, **Nonreusable function** interface packaging, PX4 Host Target, fixed step 0.004 s.
4. **Generate Code.** The module is written to `src/modules/px4_simulink_app`.
5. `make px4_sitl jmavsim`, fly, then export the log with `ulog2csv`. The `complementary_filter` and `vehicle_attitude` CSVs go into [`../logs`](../logs).

Generated code (`*_ert_rtw/`, `slprj/`) is not stored; Simulink regenerates it on every build.
