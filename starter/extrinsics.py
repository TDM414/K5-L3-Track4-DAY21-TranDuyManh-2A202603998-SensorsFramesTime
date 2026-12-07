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
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    scan_t = log.lidar["scan_stamp"][cen["scan_id"]]
    m_lid = (scan_t >= t0) & (scan_t <= t1)

    cam = log.camera
    m_cam = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)

    lid_pids = set(int(p) for p in cen["pole_id"][m_lid])
    cam_pids = set(int(p) for p in cam["pole_id"][m_cam])
    common = sorted(lid_pids & cam_pids)

    if not common:
        return {
            "pole_id": np.array([], dtype=int),
            "Z": np.array([], dtype=float),
            "du": np.array([], dtype=float),
            "dv": np.array([], dtype=float),
            "c_L": np.zeros((0, 3), dtype=float),
            "uv_cam": np.zeros((0, 2), dtype=float),
        }

    c_L = np.array([cen["c_L"][m_lid & (cen["pole_id"] == pid)].mean(axis=0) for pid in common], dtype=float)
    uv_cam = np.array(
        [[cam["u"][m_cam & (cam["pole_id"] == pid)].mean(),
          cam["v"][m_cam & (cam["pole_id"] == pid)].mean()] for pid in common],
        dtype=float,
    )

    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    c_C = frames.transform(T_C_L, c_L)
    uv_lid, _ = camera.project(calib["K"], c_C)
    return {
        "pole_id": np.asarray(common, dtype=int),
        "Z": c_C[:, 2],
        "du": uv_lid[:, 0] - uv_cam[:, 0],
        "dv": uv_lid[:, 1] - uv_cam[:, 1],
        "c_L": c_L,
        "uv_cam": uv_cam,
    }


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z_arr = np.asarray(Z, float)
    du_arr = np.asarray(du, float)
    if np.unique(np.round(Z_arr, 9)).size < 2:
        raise ValueError("Cần ít nhất 2 khoảng cách Z khác nhau để phân loại sai lệch")
    A = np.column_stack([np.ones_like(Z_arr), 1.0 / Z_arr])
    coef, *_ = np.linalg.lstsq(A, du_arr, rcond=None)
    a_px, b_px_m = float(coef[0]), float(coef[1])
    f_val = float(f)
    theta_deg = float(np.degrees(np.arctan(a_px / f_val)))
    d_m = float(b_px_m / f_val)
    if abs(d_m) < 0.01:
        kind = "rotation"
    elif abs(a_px) < 1.0:
        kind = "translation"
    else:
        kind = "both"
    return {
        "a_px": a_px,
        "b_px_m": b_px_m,
        "theta_deg": theta_deg,
        "d_m": d_m,
        "kind": kind,
    }


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    res = pole_residuals(log, calib, "S0")
    if init is None:
        init = classify_offset(res["Z"], res["du"], calib["K"][0, 0])

    c_L = res["c_L"]
    uv_cam = res["uv_cam"]
    K = calib["K"]
    R_old = calib["T_B_L"][:3, :3]
    t_old = calib["T_B_L"][:3, 3]
    T_C_B = frames.inv_T(calib["T_B_C"])

    def eval_rms(theta_deg: float, d_m: float) -> tuple[float, np.ndarray]:
        T_B_L_new = frames.make_T(frames.rot_z(np.radians(theta_deg)) @ R_old, t_old + np.array([0.0, d_m, 0.0]))
        T_C_L = frames.chain(T_C_B, T_B_L_new)
        uv_hat, _ = camera.project(K, frames.transform(T_C_L, c_L))
        return camera.reprojection_rmse(uv_cam, uv_hat), T_B_L_new

    rms_before, _ = eval_rms(0.0, 0.0)

    def search_grid(thetas: np.ndarray, ds: np.ndarray) -> tuple[float, float, float]:
        best_rms = float("inf")
        best_th, best_d = float(thetas[0]), float(ds[0])
        for th in thetas:
            for d in ds:
                rms, _ = eval_rms(float(th), float(d))
                if rms < best_rms:
                    best_rms, best_th, best_d = rms, float(th), float(d)
        return best_th, best_d, best_rms

    th0, d0 = float(init["theta_deg"]), float(init["d_m"])
    coarse_th = np.linspace(th0 - span_deg, th0 + span_deg, 31)
    coarse_d = np.linspace(d0 - span_m, d0 + span_m, 31)
    best_th, best_d, _ = search_grid(coarse_th, coarse_d)

    step_th = (2.0 * span_deg) / 30.0
    step_d = (2.0 * span_m) / 30.0
    fine_th = np.linspace(best_th - 1.5 * step_th, best_th + 1.5 * step_th, 31)
    fine_d = np.linspace(best_d - 1.5 * step_d, best_d + 1.5 * step_d, 31)
    best_th, best_d, best_rms = search_grid(fine_th, fine_d)

    _, T_B_L_best = eval_rms(best_th, best_d)
    new_calib = dict(calib)
    new_calib["T_B_L"] = T_B_L_best
    return new_calib, {
        "theta_deg": float(best_th),
        "d_m": float(best_d),
        "rms_before_px": float(rms_before),
        "rms_after_px": float(best_rms),
    }
