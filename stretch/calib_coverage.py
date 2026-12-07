"""ST3: So sánh hai cách phủ ảnh khi hiệu chuẩn camera bằng bàn cờ mô phỏng."""
from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import matplotlib
import numpy as np

from lib.io import LAB, write_json

matplotlib.use("Agg")
from matplotlib import pyplot as plt

IMAGE_SIZE = (1280, 720)
K_TRUE = np.array([[800.0, 0.0, 640.0], [0.0, 820.0, 360.0], [0.0, 0.0, 1.0]])
DIST_TRUE = np.array([-0.24, 0.09, 0.0, 0.0, 0.0])
NOISE_PX = 0.30
SQUARE_M = 0.035
INITIAL_FOV_DEG = 70.0


def target_grid():
    x, y = np.meshgrid(np.arange(9) - 4, np.arange(6) - 2.5)
    return np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size))).astype(np.float32) * SQUARE_M


def render_corners(target, centers, rotations, depths, noise):
    views = []
    target = target.astype(float)
    for center, rotation, depth, corner_noise in zip(centers, rotations, depths, noise):
        uv = center * IMAGE_SIZE
        xy = (uv - K_TRUE[:2, 2]) / K_TRUE.diagonal()[:2]
        translation = depth * np.r_[xy, 1.0]

        # Nghiêng bàn cờ so với tia nhìn tới tâm để giữ cùng độ xiên khi đổi vị trí trên ảnh.
        axis = np.array([-xy[1], xy[0], 0.0])
        norm = np.linalg.norm(axis)
        facing = cv2.Rodrigues(axis * (np.arctan(norm) / norm))[0] if norm else np.eye(3)
        tilt = cv2.Rodrigues(rotation)[0]
        rvec = cv2.Rodrigues(facing @ tilt)[0]
        image, _ = cv2.projectPoints(target, rvec, translation, K_TRUE, DIST_TRUE)
        noisy = image[:, 0, :] + corner_noise
        if np.any((noisy < 0) | (noisy >= IMAGE_SIZE)):
            raise ValueError("Một góc bàn cờ đã ra ngoài ảnh")
        views.append(noisy.astype(np.float32))
    return views


def calibrate(target, views):
    width, height = IMAGE_SIZE
    f_guess = 0.5 * width / np.tan(np.deg2rad(INITIAL_FOV_DEG / 2))
    initial = np.array([[f_guess, 0, width / 2], [0, f_guess, height / 2], [0, 0, 1]])
    flags = cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3 | cv2.CALIB_USE_INTRINSIC_GUESS
    criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 100, 1e-10)
    rms, estimated, _, _, _ = cv2.calibrateCamera(
        [target] * len(views), views, IMAGE_SIZE, initial, None, flags=flags, criteria=criteria)
    points = np.concatenate(views)
    footprint = cv2.contourArea(cv2.convexHull(points)) / np.prod(IMAGE_SIZE)
    fx, fy = estimated.diagonal()[:2]
    return {"rms_px": rms, "fx_px": fx, "fy_px": fy, "fx_abs_error_px": abs(fx - K_TRUE[0, 0]),
            "fy_abs_error_px": abs(fy - K_TRUE[1, 1]), "image_hull_pct": 100.0 * footprint}


def run(output_dir, seed=21, n_trials=24):
    rng = np.random.default_rng(seed)
    target = target_grid()
    u, v = np.meshgrid([0.16, 0.39, 0.61, 0.84], [0.16, 0.50, 0.84])
    wide = np.column_stack((u.ravel(), v.ravel()))
    n_views = len(wide)
    trials = {"center": [], "wide": []}
    example = {}
    for trial in range(n_trials):
        rotations = np.deg2rad(rng.uniform(-14, 14, (n_views, 3)))
        depths = rng.uniform(1.0, 1.85, n_views)
        noise = rng.normal(0.0, NOISE_PX, (n_views, len(target), 2))
        jitter = rng.uniform(-0.035, 0.035, (n_views, 2))
        for label, centers in (("center", 0.50 + jitter), ("wide", wide + jitter)):
            views = render_corners(target, centers, rotations, depths, noise)
            trials[label].append(calibrate(target, views))
            if trial == 0:
                example[label] = np.concatenate(views)

    metrics = ("rms_px", "fx_abs_error_px", "fy_abs_error_px", "image_hull_pct")
    summary = {label: {f"median_{key}": float(np.median([row[key] for row in rows])) for key in metrics}
               for label, rows in trials.items()}
    report = {"seed": seed, "n_trials": n_trials, "views_per_trial": n_views, "corners_per_view": len(target),
              "square_m": SQUARE_M, "image_size_px": IMAGE_SIZE, "noise_per_axis_px": NOISE_PX,
              "initial_horizontal_fov_deg": INITIAL_FOV_DEG,
              "opencv_version": cv2.__version__, "K_true": K_TRUE, "dist_true": DIST_TRUE,
              "summary": summary, "trials": trials}
    write_json(output_dir / "stretch_ST3.json", report)

    fig, axes = plt.subplots(1, 3, figsize=(12, 3.8), layout="constrained")
    rms_ax = axes[2]
    for ax, label, name, color in zip(axes[:2], trials, ("Vùng giữa", "Phủ đều"), ("#cf602c", "#18788f")):
        ax.scatter(*example[label].T, s=3, alpha=0.4, color=color)
        cover = summary[label]["median_image_hull_pct"]
        ax.set(title=f"{name} · phủ {cover:.1f}%", xlim=(0, IMAGE_SIZE[0]),
               ylim=(IMAGE_SIZE[1], 0), xlabel="u (px)", ylabel="v (px)")
        ax.set_aspect("equal")
        rms_ax.scatter([row["rms_px"] for row in trials[label]],
                       [row["fx_abs_error_px"] for row in trials[label]], s=23, alpha=0.7, color=color, label=name)
    rms_ax.set(title=f"{n_trials} cặp lần hiệu chuẩn",
               xlabel="RMS tái chiếu (px)", ylabel="Sai số tuyệt đối fₓ (px)")
    rms_ax.grid(alpha=0.23)
    rms_ax.legend()
    fig.savefig(output_dir / "stretch_ST3_coverage.png", dpi=160)
    plt.close(fig)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=LAB / "results")
    parser.add_argument("--seed", type=int, default=21)
    parser.add_argument("--trials", type=int, default=24)
    args = parser.parse_args()
    if args.trials < 1:
        parser.error("--trials phải lớn hơn 0")
    for label, row in run(args.output_dir, args.seed, args.trials).items():
        print(f"ST3 {label}: RMS {row['median_rms_px']:.3f} px, sai số fx {row['median_fx_abs_error_px']:.2f} px")


if __name__ == "__main__":
    main()
