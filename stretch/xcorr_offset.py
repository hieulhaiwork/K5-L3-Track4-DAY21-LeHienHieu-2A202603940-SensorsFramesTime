"""ST2: Ước lượng độ trễ LiDAR bằng tương quan yaw-rate với odometry."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib
import numpy as np

from lib.io import DEFAULT_LOG, LAB, load_log, write_json
from lib.poles import scan_centers
from starter.timing import interp_pose

matplotlib.use("Agg")
from matplotlib import pyplot as plt


def pole_yaw_rates(log, margin_s=0.85):
    start, end = log.segment("S3")
    centers = scan_centers(log.lidar, log.calib["pole_radius"])
    scan = centers["scan_id"]
    raw_time = log.lidar["scan_stamp"][scan] + centers["t_rel"]
    x, y = centers["c_L"][:, :2].T
    bearing = np.arctan2(y, x)

    intervals = []
    for pole in np.unique(centers["pole_id"]):
        indices = np.flatnonzero(centers["pole_id"] == pole)
        indices = indices[np.argsort(scan[indices])]
        early, late = indices[:-1], indices[1:]
        adjacent = ((scan[late] - scan[early] == 1) & (raw_time[early] >= start - margin_s)
                    & (raw_time[late] <= end + margin_s))
        early, late = early[adjacent], late[adjacent]
        delta = bearing[late] - bearing[early]
        turn = -np.arctan2(np.sin(delta), np.cos(delta))
        intervals.append(np.column_stack((raw_time[early], raw_time[late], turn)))

    if not intervals or sum(len(rows) for rows in intervals) < 3:
        raise ValueError("Cần ít nhất ba cặp tâm cọc từ các vòng quét liên tiếp quanh S3")
    return np.concatenate(intervals).T


def estimate_from_yaw(log, grid_ms):
    t0, t1, turn = pole_yaw_rates(log)
    lags = np.asarray(grid_ms, float)[:, None] / 1000.0
    first, last = log.odom["t"][[0, -1]]
    common = (t0 - lags.max() >= first) & (t1 - lags.min() <= last)
    t0, t1, turn = t0[common], t1[common], turn[common]
    if len(t0) < 3:
        raise ValueError("Cần ít nhất ba cặp có pose hợp lệ trên toàn dải trễ")
    duration = t1 - t0
    lidar_rate = turn / duration
    lidar_centered = lidar_rate - lidar_rate.mean()

    # Tính tốc độ trung bình của odom trên đúng cửa sổ mà LiDAR dùng để lấy sai phân.
    yaw0 = interp_pose(t0 - lags, log.odom)[2]
    yaw1 = interp_pose(t1 - lags, log.odom)[2]
    odom_rate = (yaw1 - yaw0) / duration
    odom_centered = odom_rate - odom_rate.mean(axis=1, keepdims=True)
    norm = np.linalg.norm(odom_centered, axis=1) * np.linalg.norm(lidar_centered)
    with np.errstate(invalid="ignore", divide="ignore"):
        correlation = (odom_centered @ lidar_centered) / norm
    if np.ptp(lidar_rate) < 0.1 or np.ptp(odom_rate) < 0.1 or not np.isfinite(correlation).any():
        raise ValueError("Chuyển động quanh S3 thiếu biến thiên yaw-rate để tìm độ trễ")

    best = int(np.nanargmax(correlation))
    return best, correlation, (t0 + t1) / 2, lidar_rate, odom_rate


def run(log_dir, cp5_path, output_dir):
    log = load_log(log_dir)
    grid_ms = np.arange(-50.0, 250.01, 0.25)
    best, corr, time, lidar_rate, odom_rate = estimate_from_yaw(log, grid_ms)
    tau_ms = float(grid_ms[best])
    cp5_ms = json.loads(cp5_path.read_text(encoding="utf-8"))["tau_ms"]
    zero = int(np.argmin(np.abs(grid_ms)))
    report = {"mshv": log.meta["mshv"], "n_intervals": len(time), "tau_xcorr_ms": tau_ms,
              "tau_cp5_ms": cp5_ms, "delta_ms": tau_ms - cp5_ms, "peak_correlation": float(corr[best]),
              "correlation_at_zero_lag": float(corr[zero]), "grid_ms": grid_ms,
              "correlation": [float(r) if np.isfinite(r) else None for r in corr]}
    write_json(output_dir / "stretch_ST2.json", report)

    fig, (signals, lags) = plt.subplots(1, 2, figsize=(10, 4), layout="constrained")
    signals.scatter(time, np.degrees(lidar_rate), s=9, alpha=0.5, label="LiDAR (timestamp gốc)")
    order = np.argsort(time)
    signals.plot(time[order], np.degrees(odom_rate[best, order]), color="#ce582a", label="Odom dịch +τ")
    signals.set(xlabel="Thời gian theo LiDAR (s)", ylabel="Tốc độ yaw (°/s)")
    signals.legend(loc="lower center", fontsize=8)
    lags.plot(grid_ms, corr, color="#247894")
    lags.axvline(tau_ms, color="#ce582a", label=f"Tương quan: {tau_ms:.2f} ms")
    lags.axvline(cp5_ms, color="#4d5260", linestyle="--", label=f"CP5: {cp5_ms:.2f} ms")
    lags.set(xlabel="Độ trễ thử τ (ms)", ylabel="Hệ số tương quan Pearson")
    lags.legend(loc="lower center", fontsize=8)
    for ax in (signals, lags):
        ax.grid(alpha=0.23)
    fig.savefig(output_dir / "stretch_ST2_xcorr.png", dpi=160)
    plt.close(fig)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log", type=Path, default=DEFAULT_LOG)
    parser.add_argument("--cp5", type=Path, default=LAB / "results" / "cp5_time.json")
    parser.add_argument("--output-dir", type=Path, default=LAB / "results")
    args = parser.parse_args()
    report = run(args.log, args.cp5, args.output_dir)
    print(f"ST2: LiDAR–odom {report['tau_xcorr_ms']:.2f} ms, CP5 {report['tau_cp5_ms']:.2f} ms")


if __name__ == "__main__":
    main()
