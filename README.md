# PX4 Flight Stack Modification: Complementary Filter Module

A complementary-filter attitude estimator added to the **PX4 Autopilot** flight stack. I designed and tested it in Simulink, generated a PX4 module from it with Embedded Coder, compared it with EKF2 in SITL flights, and streamed its output over MAVLink to a companion computer.

UDC GNC Team, Cairo University UAV Development Centre, 2026.

![Roll: complementary filter vs EKF2](media/task4_px4/ekf_roll_comparison.png)

## Highlights

| Task | What was done |
|---|---|
| 1. Setup | PX4 SITL with Gazebo and QGroundControl on WSL2 |
| 2. Architecture | Mapped the PX4 data path and chose the module insertion point |
| 3. Filter design | Simulink model tested with noisy sensors at τ = 0.98 and 0.5 |
| 4. PX4 integration | Embedded Coder module in PX4 v1.14; agrees with EKF2 within about 0.5° in level flight |
| 5. Companion computer | Custom MAVLink stream sending the angles over UDP to a Python receiver |

![System architecture](media/architecture.png)

## Repository structure

```
simulink/              # filter test model and the PX4 deployment model
logs/                  # five SITL flights: filter output and EKF2 attitude (CSV)
analysis/              # MATLAB and Python comparison scripts
modules/hello_world/   # first C++ work-queue module
media/                 # screenshots and figures, by task
docs/                  # technical report and PX4 architecture guide
```

Full write-up, with setup steps, Simulink models, test results and the MAVLink integration: **[Technical report](docs/Technical_Report.md)**

## Tools

PX4 v1.14 · Gazebo · jMAVSim · QGroundControl · MATLAB / Simulink · Embedded Coder · UAV Toolbox for PX4 · C++ · MAVLink · Python
