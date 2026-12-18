# PX4 Flight Stack Modification: Technical Report

UDC GNC Team, Cairo University UAV Development Centre, 2026

This project develops, integrates and validates a complementary-filter attitude-estimation module in the PX4 flight stack. It moves from setting up a PX4 simulation environment, to analysing the architecture, designing the filter, integrating it with PX4 through Simulink code generation, and streaming its output to a companion computer.

| Task | Deliverable |
|---|---|
| 1 | PX4 SITL, Gazebo and QGroundControl setup |
| 2 | PX4 architecture analysis and module insertion point |
| 3 | Complementary-filter design, simulation and code generation |
| 4 | PX4/Simulink implementation and EKF2 comparison |
| 5 | Companion-computer MAVLink integration |

---

## Task 1: PX4 simulation environment

### Setup

```bash
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
bash ./PX4-Autopilot/Tools/setup/ubuntu.sh
```

QGroundControl was installed inside Ubuntu (WSL2) as an AppImage, so the ground station and the simulation run on the same system:

```bash
wget https://d176tv9ibo4jno.cloudfront.net/latest/QGroundControl-x86_64.AppImage
chmod +x ./QGroundControl-x86_64.AppImage
```

With QGroundControl open, the X500 quadcopter simulation is started from the PX4 folder:

```bash
cd ~/PX4-Autopilot
make px4_sitl gz_x500
```

### Result

![PX4 SITL build and startup](../media/task1_setup/sitl_build.png)

![SITL connected to QGroundControl](../media/task1_setup/sitl_qgc_gazebo.png)

Running QGroundControl on Windows against PX4 SITL in WSL2 did not connect reliably; running it inside Ubuntu was the dependable setup. Other setup steps only needed the standard missing packages.

---

## Task 2: PX4 architecture and module insertion point

![Simplified data flow](../media/task2_architecture/px4_flow_simple.png)

![Module flow](../media/task2_architecture/px4_module_flow.png)

| Module | Role |
|---|---|
| `sensors` | Applies sensor calibration and publishes `sensor_combined` |
| `ekf2` | Estimates attitude and position from the IMU and other sensors; publishes `vehicle_attitude` |
| `commander` | Flight-state machine: arming, disarming, mode changes and safety logic |
| `navigator` | Missions, waypoints, hold and return-to-home |
| `mc_att_control` | Multicopter attitude P-controller: attitude setpoints to rate setpoints |
| `mc_rate_control` | Multicopter rate PID controller: rate setpoints to actuator commands |
| `mavlink` | Communication with the ground-control station |
| `control_allocator` | Maps actuator commands to individual motor or servo outputs |
| `simulator_sih` | Software-in-hardware simulation for multirotors and fixed-wing vehicles |
| `airspeed_estimator` | Validated indicated, calibrated and true airspeed |
| `flight_mode_manager` | Generates controller setpoints from the active flight mode |

**Insertion point.** The filter is a PX4 module under `src/modules/`. There it takes part in PX4's module framework, exchanges data through uORB topics and is built with the rest of the firmware. It reads `sensor_combined`, the same input as EKF2, and publishes its own topic, so it runs alongside EKF2 without changing it.

---

## Task 3: Complementary filter module

### Equations

**Gyroscope.** Euler angle rates from the body rates p, q, r:

φ̇ = p + q sin φ tan θ + r cos φ tan θ
θ̇ = q cos φ − r sin φ

integrated each step: φ̂[k] = φ̂[k−1] + φ̇ Δt, θ̂[k] = θ̂[k−1] + θ̇ Δt.

**Accelerometer.** φ̂ = tan⁻¹(a_y / a_z), θ̂ = sin⁻¹(a_x / g).

**Fusion.** θ̂ = τ θ̂_gyro + (1 − τ) θ̂_acc, and the same for roll. τ sets the balance between the gyroscope's responsiveness and the accelerometer's drift correction.

### Simulink model

Sample time 0.004 s. Two settings were tested, τ = 0.98 and τ = 0.5, with noise added to make the simulation realistic:

| Parameter | Value |
|---|---|
| Accelerometer noise power | 0.0001 |
| Gyroscope noise power | 0.00001 |

The accelerometer gets more noise because it is more sensitive to vibration and high-frequency disturbances.

Accelerometer subsystem:

![Accelerometer subsystem](../media/task3_filter/sim_accel_subsystem.png)

Gyroscope subsystem:

![Gyroscope subsystem](../media/task3_filter/sim_gyro_subsystem.png)

Full filter:

![Full complementary-filter model](../media/task3_filter/sim_full_model.png)

### Tests

**Static test:** gyroscope [0, 0, 0], accelerometer [0, 0, 9.81].

![Static test](../media/task3_filter/unit_test_static.png)

**Constant roll-rate test:** gyroscope [0.02, 0, 0] rad/s, accelerometer [0, 0, 9.81].

![Constant roll-rate test](../media/task3_filter/unit_test_roll_rate.png)

### Conclusions

Lowering τ gives more weight to the accelerometer: drift is corrected faster, but more high-frequency noise reaches the output. In the constant roll-rate test the gyro-only estimate accumulates bias and diverges; the accelerometer term provides the long-term correction that limits it.

| | τ = 0.5 | τ = 0.98 |
|---|---|---|
| Noise level | High | Low |
| Drift-correction speed | Fast | Slow |
| Accelerometer weighting | 50% | 2% |
| Gyroscope weighting | 50% | 98% |
| Best suited for | High-drift environments | Low-vibration environments |

### Code generation

C++ was generated from the model with Embedded Coder and the UAV Toolbox Support Package:

| Setting | Value |
|---|---|
| System target file | `ert.tlc` (Embedded Real-Time) |
| Language | C++ |
| Code interface packaging | Nonreusable function |
| Hardware board | PX4 Host Target |
| Fixed step size | 0.004 s |
| Solver | Discrete (no continuous states) |

The interface packaging must be **Nonreusable function**, not a C++ class, which can cause PX4 build incompatibilities. The generated `CF.cpp` holds the noise sources, the discrete state update (`CF_step`), initialisation (`CF_initialize`) and termination.

---

## Task 4: Complementary filter in PX4

### Environment

- WSL with **Ubuntu 22.04** (`wsl.exe --install -d Ubuntu-22.04`). Ubuntu 24.04 is not compatible with the Simulink UAV Toolbox in this workflow.
- **UAV Toolbox Support Package for PX4 Autopilots**, with *Disable multi-copter and fixed-wing controller modules* left **unchecked**, otherwise the simulated quadcopter cannot be flown.
- **PX4 v1.14.4**, the latest version supported with MATLAB R2025b.

![UAV Toolbox Support Package for PX4](../media/task4_px4/uav_toolbox_px4.png)

![Keep the PX4 controllers enabled](../media/task4_px4/hardware_setup_controllers.png)

### Simulink implementation

Final model: a uORB Read block takes `sensor_combined`; its `gyro_integral_dt` (µs) is scaled by 10⁻⁶ to give Δt in seconds; the filter subsystem outputs θ and φ, which are published with a timestamp by a uORB Write block on `complementary_filter`.

![Final PX4 model](../media/task4_px4/px4_model_sensor_combined.png)

Two other input options were evaluated. The PX4 Sensor block gave noisier data and less consistent agreement with EKF2. A version with separate `sensor_accel` and `sensor_gyro` uORB Read blocks gave a slightly larger difference from EKF2. Reading `sensor_combined` gave the best results.

![Version with separate accelerometer and gyroscope inputs](../media/task4_px4/px4_model_accel_gyro.png)

### Module creation and logs

1. Create a `.msg` file with the fields the model publishes (`complementary_filter`: timestamp, theta, phi).
2. In Embedded Coder, **Generate Code**. The module files are added to `PX4-Autopilot-v1.14/src/modules/px4_simulink_app`.
3. Build and run:
   ```bash
   cd ~/PX4-Autopilot-v1.14
   make px4_sitl jmavsim
   ```
4. The ULog file is written to `build/px4_sitl_default/rootfs/log`.
5. Convert it with `ulog2csv` and compare the filter and EKF2 outputs in MATLAB (`analysis/plot_compare.m`) or Python (`analysis/compare_cf_ekf2.py`).

### EKF2 comparison

![Roll comparison](../media/task4_px4/ekf_roll_comparison.png)

![Pitch comparison](../media/task4_px4/ekf_pitch_comparison.png)

RMSE of the filter against EKF2 over the five logged flights, in degrees. "Level" covers the samples where EKF2 reads less than 1° in both roll and pitch.

| Run | Duration (s) | Roll, whole flight | Pitch, whole flight | Roll, level | Pitch, level |
|---|---|---|---|---|---|
| 06_10_25 | 116 | 1.95 | 4.11 | 0.46 | 0.58 |
| 07_17_33 | 107 | 2.75 | 4.58 | 0.32 | 0.56 |
| 07_25_34 | 101 | 2.14 | 1.81 | 0.12 | 0.20 |
| 07_31_00 | 174 | 2.31 | 3.61 | 0.26 | 0.44 |
| 07_53_14 | 114 | 2.93 | 4.72 | 0.37 | 0.62 |

The filter output was logged at a steady 250 Hz in every run.

![One manoeuvre in detail](../media/task4_px4/cf_vs_ekf2_zoom.png)

### Discussion

In level flight and hover the filter agrees with EKF2 to within about half a degree, with no drift over flights of up to three minutes.

During manoeuvres it reacts at the same moment as EKF2 but shows smaller peak angles and returns towards zero sooner, for two reasons:

1. **Time constant.** The blend's time constant is τ Δt / (1 − τ) ≈ 0.2 s at τ = 0.98 and 250 Hz, so the accelerometer term takes over after a fraction of a second.
2. **What a multirotor's accelerometer measures.** While the vehicle accelerates, the accelerometer reads the thrust direction, close to the body z-axis, rather than gravity, so its tilt estimate stays near zero.

EKF2 also fuses GPS velocity and models the vehicle's acceleration, which is why it is PX4's primary estimator; the complementary filter is a lightweight alternative that is accurate in steady flight.

---

## Task 5: Companion-computer integration

### Architecture

![Companion architecture](../media/task5_companion/companion_architecture.png)

PX4 runs in WSL while the simulated companion computer runs natively on Windows, and the data crosses the WSL–Windows virtual network over UDP. This is closer to the real hardware arrangement than running both inside Ubuntu.

| Term | Meaning |
|---|---|
| Companion computer | A secondary computer, normally a Raspberry Pi; here a Python program on Windows |
| uORB | PX4's internal messaging; it cannot reach Windows directly |
| MAVLink | The protocol used to communicate with PX4 |
| MAVLink stream | Turns a PX4 uORB message into a MAVLink packet |
| UDP | Carries the MAVLink packets between WSL and Windows |

### Data bridge

The generated module publishes `complementary_filter` (θ, φ) internally. A custom MAVLink stream, `ComplementaryFilter.hpp`, converts each new sample into a standard `DEBUG_FLOAT_ARRAY` message:

```
data[0] = theta
data[1] = phi
name    = "CFA"   (Complementary Filter Angles)
```

`DEBUG_FLOAT_ARRAY` carries the custom data without defining a new MAVLink message.

### Setup

1. **Start the Windows receiver first** (UDP doesn't wait for a receiver, so packets sent before it binds to port 14556 are lost):
   ```powershell
   py -m venv .venv
   .\.venv\Scripts\python.exe -m pip install pymavlink
   .\.venv\Scripts\python.exe .\mav.py
   ```
2. **Add the stream to PX4:**
   ```bash
   cp ComplementaryFilter.hpp ~/PX4-Autopilot-v1.14/src/modules/mavlink/streams/
   ```
3. **Register it** in `src/modules/mavlink/mavlink_messages.cpp`:
   ```cpp
   #include "streams/ComplementaryFilter.hpp"
   // inside streams_list[]:
   #if defined(COMPLEMENTARY_FILTER_HPP)
       create_stream_list_item<MavlinkStreamComplementaryFilter>(),
   #endif
   ```
4. **Build and launch:** `make px4_sitl gz_x500`
5. **Check the filter publishes:** `listener complementary_filter 5` at the `pxh>` prompt.
6. **Find the Windows host IP from WSL:** `ip route | awk '/default/ {print $3; exit}'`
7. **Start the stream to Windows** (with that IP):
   ```
   mavlink start -u 14556 -o 14556 -t 172.18.64.1 -m custom -r 10000
   mavlink stream -u 14556 -s COMPLEMENTARY_FILTER -r 10
   ```

### Result

![Companion computer receiving the filter angles](../media/task5_companion/companion_output.png)

The Windows receiver prints live θ and φ values, confirming the full path end to end: Simulink complementary filter → PX4 uORB → MAVLink stream → UDP → companion computer.

---

## Outcome

The project set up a PX4 simulation environment, mapped the flight-stack architecture, designed and tested a complementary-filter estimator, generated PX4-compatible code from it, compared it with EKF2, and made its angles available to an external companion-computer process over MAVLink and UDP.

## Next steps

- Tune τ upwards (0.995 to 0.998) and repeat the flights to reduce the peak-angle difference from EKF2.
- Weight the accelerometer correction by how close |a| is to g, trusting it less during acceleration.
- Replace the Windows program with a Raspberry Pi and run the module on a Pixhawk flight controller.
