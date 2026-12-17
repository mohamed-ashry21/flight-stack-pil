"""Compare the complementary filter against EKF2 for logged PX4 SITL flights.

Reads the ulog2csv exports in ../logs, converts the EKF2 quaternion to roll and
pitch, aligns both estimators on the EKF2 time base and prints the RMSE for
each flight, over the whole flight and while the vehicle is level.

    python compare_cf_ekf2.py            # table for every run
    python compare_cf_ekf2.py 07_53_14   # also plots that run
"""
import sys
from pathlib import Path

import numpy as np
import pandas as pd

LOGS = Path(__file__).resolve().parent.parent / "logs"


def load(run):
    cf = pd.read_csv(LOGS / f"{run}_complementary_filter_0.csv")
    ekf = pd.read_csv(LOGS / f"{run}_vehicle_attitude_0.csv")
    cf, ekf = cf[cf.timestamp > 0], ekf[ekf.timestamp > 0]   # drop start-up rows

    q0, q1, q2, q3 = (ekf[f"q[{i}]"].to_numpy() for i in range(4))
    ekf_roll = np.degrees(np.arctan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1**2 + q2**2)))
    ekf_pitch = np.degrees(np.arcsin(np.clip(2 * (q0 * q2 - q3 * q1), -1, 1)))

    t0 = ekf.timestamp.iloc[0]
    t_cf = (cf.timestamp.to_numpy() - t0) / 1e6
    t_ekf = (ekf.timestamp.to_numpy() - t0) / 1e6
    return (t_cf, np.degrees(cf.phi.to_numpy()), np.degrees(cf.theta.to_numpy()),
            t_ekf, ekf_roll, ekf_pitch)


def stats(run):
    t_cf, cf_r, cf_p, t_ekf, ekf_r, ekf_p = load(run)
    r = np.interp(t_cf, t_ekf, ekf_r)
    p = np.interp(t_cf, t_ekf, ekf_p)
    m = (t_cf >= 0) & (t_cf <= t_ekf[-1])
    level = m & (np.abs(r) < 1) & (np.abs(p) < 1)
    rmse = lambda a, b, k: np.sqrt(np.mean((a[k] - b[k]) ** 2))
    return {
        "run": run,
        "duration_s": round(t_cf[-1]),
        "cf_rate_hz": round(1 / np.median(np.diff(t_cf))),
        "rmse_roll": rmse(cf_r, r, m), "rmse_pitch": rmse(cf_p, p, m),
        "level_rmse_roll": rmse(cf_r, r, level), "level_rmse_pitch": rmse(cf_p, p, level),
    }


def plot(run):
    import matplotlib.pyplot as plt
    t_cf, cf_r, cf_p, t_ekf, ekf_r, ekf_p = load(run)
    fig, ax = plt.subplots(2, 1, figsize=(12, 6.5), sharex=True)
    for a, e, c, name in [(ax[0], ekf_r, cf_r, "Roll φ"), (ax[1], ekf_p, cf_p, "Pitch θ")]:
        a.plot(t_ekf, e, color="#2e7d32", lw=1.8, label="EKF2")
        a.plot(t_cf, c, color="#1f5fbf", lw=1.1, label="Complementary filter")
        a.set_ylabel(f"{name} (deg)")
        a.grid(alpha=0.3)
    ax[0].legend(loc="lower left")
    ax[1].set_xlabel("Time (s)")
    fig.tight_layout()
    plt.show()


if __name__ == "__main__":
    runs = sorted(p.name.split("_complementary")[0] for p in LOGS.glob("*_complementary_filter_0.csv"))
    print(pd.DataFrame(stats(r) for r in runs).round(2).to_string(index=False))
    if len(sys.argv) > 1:
        plot(sys.argv[1])
