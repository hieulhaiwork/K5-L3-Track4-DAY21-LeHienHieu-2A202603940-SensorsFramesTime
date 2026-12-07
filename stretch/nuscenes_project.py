"""ST1: LIDAR_TOP → CAM_FRONT trên 10 keyframe của nuScenes v1.0-mini."""
from __future__ import annotations

import argparse
import json
from collections import defaultdict
from pathlib import Path

import matplotlib
import numpy as np

from lib.io import LAB, write_json
from starter import camera, frames

matplotlib.use("Agg")
from matplotlib import pyplot as plt


def pose_transform(record):
    """Đổi quaternion nuScenes theo thứ tự (w, x, y, z) sang ma trận pose."""
    quaternion = np.asarray(record["rotation"], float)
    w, x, y, z = quaternion / np.linalg.norm(quaternion)
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    rotation = np.eye(3) + 2 * (w * cross + cross @ cross)
    return frames.make_T(rotation, record["translation"])


def in_image(pixels, valid_depth, width, height):
    u, v = pixels.T
    return valid_depth & (u >= 0) & (u < width) & (v >= 0) & (v < height)


def project_sample(root, lidar, cam, calibrations, poses):
    lidar_cal = calibrations[lidar["calibrated_sensor_token"]]
    cam_cal = calibrations[cam["calibrated_sensor_token"]]
    T_B_L, T_B_C = pose_transform(lidar_cal), pose_transform(cam_cal)
    T_W_B_lidar = pose_transform(poses[lidar["ego_pose_token"]])
    T_W_B_cam = pose_transform(poses[cam["ego_pose_token"]])
    T_C_B = frames.inv_T(T_B_C)
    T_C_L_naive = T_C_B @ T_B_L
    T_C_L_motion = T_C_B @ frames.inv_T(T_W_B_cam) @ T_W_B_lidar @ T_B_L

    points = np.fromfile(root / lidar["filename"], dtype="<f4").reshape(-1, 5)[:, :3]
    no_motion, valid_naive = camera.project(cam_cal["camera_intrinsic"], frames.transform(T_C_L_naive, points))
    motion, valid_motion = camera.project(cam_cal["camera_intrinsic"], frames.transform(T_C_L_motion, points))
    size = cam["width"], cam["height"]
    visible = in_image(no_motion, valid_naive, *size) & in_image(motion, valid_motion, *size)
    return no_motion[visible], motion[visible]


def ego_speed(lidar, sample_data, poses):
    before = sample_data[lidar["prev"]] if lidar["prev"] else lidar
    after = sample_data[lidar["next"]] if lidar["next"] else lidar
    x0 = np.asarray(poses[before["ego_pose_token"]]["translation"])
    x1 = np.asarray(poses[after["ego_pose_token"]]["translation"])
    duration = (after["timestamp"] - before["timestamp"]) * 1e-6
    return float(np.linalg.norm((x1 - x0)[:2]) / duration)


def save_overlay(image_path, output, before, after, shift):
    image = plt.imread(image_path)
    height, width = image.shape[:2]
    fig, axes = plt.subplots(1, 2, figsize=(12, 4), layout="constrained")
    for ax, pixels, title in zip(axes, (before, after), ("Pose LiDAR", "Bù tới pose camera")):
        ax.imshow(image, extent=(0, width, height, 0))
        markers = ax.scatter(*pixels.T, c=shift, s=2, cmap="plasma", linewidths=0)
        ax.set(title=title, xlim=(0, width), ylim=(height, 0))
        ax.set_axis_off()
    fig.colorbar(markers, ax=axes, location="bottom", shrink=0.55, label="Độ dịch của điểm (px)")
    fig.savefig(output, dpi=150)
    plt.close(fig)


def run(root, output_dir, overlays=None):
    metadata = root / "v1.0-mini"

    def read_table(name):
        records = json.loads((metadata / f"{name}.json").read_text(encoding="utf-8"))
        return {row["token"]: row for row in records}

    scenes = read_table("scene")
    samples = read_table("sample")
    sample_data = read_table("sample_data")
    calibrations = read_table("calibrated_sensor")
    poses = read_table("ego_pose")
    sensors = read_table("sensor")
    channels = {token: sensors[cal["sensor_token"]]["channel"] for token, cal in calibrations.items()}
    keyframes = defaultdict(dict)
    for record in sample_data.values():
        channel = channels[record["calibrated_sensor_token"]]
        if record["is_key_frame"] and channel in ("LIDAR_TOP", "CAM_FRONT"):
            keyframes[record["sample_token"]][channel] = record

    per_scene = defaultdict(list)
    for token, sample in samples.items():
        if len(keyframes[token]) == 2:
            per_scene[sample["scene_token"]].append(sample)

    rows = []
    if len(per_scene) != 10:
        raise ValueError("Cần đủ 10 scene có cặp LIDAR_TOP và CAM_FRONT trong nuScenes v1.0-mini")
    if overlays is not None:
        overlays.mkdir(parents=True, exist_ok=True)

    for scene_token in sorted(per_scene, key=lambda token: scenes[token]["name"]):
        sequence = sorted(per_scene[scene_token], key=lambda sample: sample["timestamp"])
        sample = sequence[len(sequence) // 2]
        lidar, cam = (keyframes[sample["token"]][channel] for channel in ("LIDAR_TOP", "CAM_FRONT"))
        before, after = project_sample(root, lidar, cam, calibrations, poses)
        if not len(before):
            raise ValueError(f"Không có điểm chung nằm trong ảnh của sample {sample['token']}")
        shift = np.linalg.norm(after - before, axis=1)
        scene_name = scenes[scene_token]["name"]
        rows.append({"scene": scene_name, "sample_token": sample["token"],
                     "speed_m_s": ego_speed(lidar, sample_data, poses),
                     "camera_minus_lidar_ms": (cam["timestamp"] - lidar["timestamp"]) * 1e-3,
                     "points_in_both": len(shift), "median_shift_px": float(np.median(shift))})
        if overlays is not None:
            save_overlay(root / cam["filename"], overlays / f"{scene_name}.png", before, after, shift)

    speed, medians = ([row[key] for row in rows] for key in ("speed_m_s", "median_shift_px"))
    report = {"dataset": "nuScenes v1.0-mini", "n_samples": len(rows),
              "median_of_sample_shifts_px": float(np.median(medians)), "samples": rows}
    write_json(output_dir / "stretch_ST1.json", report)

    fig, ax = plt.subplots(figsize=(7.2, 4.3), layout="constrained")
    delays = [abs(row["camera_minus_lidar_ms"]) for row in rows]
    markers = ax.scatter(speed, medians, c=delays, cmap="viridis", s=66, edgecolors="#1c2430")
    fig.colorbar(markers, ax=ax, label="Chênh timestamp tuyệt đối (ms)")
    ax.set(title="nuScenes-mini · LIDAR_TOP → CAM_FRONT", xlabel="Tốc độ xe (m/s)",
           ylabel="Trung vị độ dịch của điểm (px)", xlim=(-0.25, max(speed) + 0.45), ylim=(-0.55, None))
    ax.grid(alpha=0.23)
    fig.savefig(output_dir / "stretch_ST1_speed.png", dpi=160)
    plt.close(fig)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataroot", required=True, type=Path, help="Thư mục chứa v1.0-mini/ và samples/")
    parser.add_argument("--output-dir", type=Path, default=LAB / "results")
    parser.add_argument("--overlays", type=Path, help="Lưu ảnh phủ điểm để xem cục bộ ngoài bài nộp")
    args = parser.parse_args()
    report = run(args.dataroot, args.output_dir, args.overlays)
    print(f"ST1: {report['n_samples']} sample, trung vị các mức dịch = {report['median_of_sample_shifts_px']:.3f} px")


if __name__ == "__main__":
    main()
