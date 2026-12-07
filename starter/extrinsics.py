"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

import numpy as np

from lib.poles import scan_centers

from . import camera, frames


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    """Độ lệch pixel giữa tâm cọc từ LiDAR (đã chiếu lên ảnh) và vị trí cọc camera phát hiện, trung bình theo từng cọc.

    Các bước:
      1. Lấy tâm cọc trong {L} (lib.poles.scan_centers) ở các vòng quét có scan_stamp thuộc đoạn;
         lấy trung bình theo từng cọc.
      2. Lấy (u, v) của camera có t_meas thuộc đoạn; lấy trung bình theo từng cọc.
      3. Đưa tâm LiDAR sang {C} bằng frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]).
      4. Chiếu lên ảnh bằng camera.project.
    Chỉ giữ các cọc có ở cả hai nguồn.

    Trả dict các mảng (theo pole_id tăng dần): pole_id, Z (độ sâu trong {C}, m), du, dv (px, LiDAR − camera),
    c_L (n, 3) tâm trung bình trong {L}, uv_cam (n, 2).
    """
    start, end = log.segment(segment)
    centers = scan_centers(log.lidar, calib["pole_radius"])
    stamp = log.lidar["scan_stamp"][centers["scan_id"]]
    lidar_mask = (stamp >= start) & (stamp <= end)
    cam = log.camera
    cam_mask = (cam["t_meas"] >= start) & (cam["t_meas"] <= end)
    pole_ids = np.intersect1d(centers["pole_id"][lidar_mask], cam["pole_id"][cam_mask])

    c_L = np.empty((len(pole_ids), 3))
    uv_cam = np.empty((len(pole_ids), 2))
    pixels = np.column_stack((cam["u"], cam["v"]))
    for i, pole_id in enumerate(pole_ids):
        c_L[i] = centers["c_L"][lidar_mask & (centers["pole_id"] == pole_id)].mean(axis=0)
        uv_cam[i] = pixels[cam_mask & (cam["pole_id"] == pole_id)].mean(axis=0)

    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    points_C = frames.transform(T_C_L, c_L)
    uv_lidar, _ = camera.project(calib["K"], points_C)
    du, dv = (uv_lidar - uv_cam).T
    return {"pole_id": pole_ids, "Z": points_C[:, 2], "du": du, "dv": dv,
            "c_L": c_L, "uv_cam": uv_cam}


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z, du = np.asarray(Z, float), np.asarray(du, float)
    valid = np.isfinite(Z) & (Z > 0) & np.isfinite(du)
    Z, du = Z[valid], du[valid]
    if np.unique(Z).size < 2:
        raise ValueError("Cần ít nhất hai độ sâu khác nhau")
    design = np.column_stack((np.ones_like(Z), 1.0 / Z))
    a, b = np.linalg.lstsq(design, du, rcond=None)[0]
    d = b / f
    if abs(d) < 0.01:
        kind = "rotation"
    elif abs(a) < 1.0:
        kind = "translation"
    else:
        kind = "both"
    return {"a_px": float(a), "b_px_m": float(b),
            "theta_deg": float(np.degrees(np.arctan(a / f))), "d_m": float(d), "kind": kind}


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    residuals = pole_residuals(log, calib)
    K = calib["K"]
    if init is None:
        init = classify_offset(residuals["Z"], residuals["du"], K[0, 0])

    valid = (residuals["Z"] > 0) & np.isfinite(residuals["uv_cam"]).all(axis=1)
    c_L, uv_cam = residuals["c_L"][valid], residuals["uv_cam"][valid]
    if not len(c_L):
        raise ValueError("Không có cọc chung hợp lệ trong S0")
    T_B_L = calib["T_B_L"]
    T_C_B = frames.inv_T(calib["T_B_C"])

    def correction(theta_deg, d):
        R = frames.rot_z(np.radians(theta_deg)) @ T_B_L[:3, :3]
        return frames.make_T(R, T_B_L[:3, 3] + [0.0, d, 0.0])

    def cost(theta_deg, d):
        points_C = frames.transform(T_C_B @ correction(theta_deg, d), c_L)
        uv, visible = camera.project(K, points_C)
        # So sánh mọi ứng viên trên cùng một tập cọc.
        if not visible.all():
            return float("inf")
        return camera.reprojection_rmse(uv_cam, uv)

    def search(theta_center, d_center, theta_span, d_span):
        theta_grid = theta_center + np.linspace(-theta_span, theta_span, 31)
        d_grid = d_center + np.linspace(-d_span, d_span, 31)
        return min((cost(theta, d), float(theta), float(d)) for theta in theta_grid for d in d_grid)

    _, theta, d = search(init["theta_deg"], init["d_m"], span_deg, span_m)
    after, theta, d = search(theta, d, span_deg / 10, span_m / 10)
    corrected = dict(calib, T_B_L=correction(theta, d))
    return corrected, {"theta_deg": theta, "d_m": d,
                       "rms_before_px": cost(0.0, 0.0), "rms_after_px": after}
