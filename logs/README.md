# SITL flight logs

Five flights of the simulated quadcopter in PX4 SITL with Gazebo Classic, exported from the `.ulg` logs with `ulog2csv`. Each flight has two files, named by the log's start time:

| File | Topic | Columns |
|---|---|---|
| `<run>_complementary_filter_0.csv` | Complementary filter output, 250 Hz | `timestamp` (µs), `theta`, `phi` (rad) |
| `<run>_vehicle_attitude_0.csv` | EKF2 attitude | `timestamp` (µs), quaternion `q[0..3]`, reset fields |

| Run | Duration |
|---|---|
| `06_10_25` | 116 s |
| `07_17_33` | 107 s |
| `07_25_34` | 101 s |
| `07_31_00` | 174 s |
| `07_53_14` | 114 s (the run shown in the README) |

The first row of each filter file is a zero placeholder written at start-up; the analysis scripts drop rows with `timestamp = 0`.
