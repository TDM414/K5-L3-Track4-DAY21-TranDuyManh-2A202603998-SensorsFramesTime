"""Stretch ST2: ước lượng τ bằng cross-correlation yaw-rate odom ↔ LiDAR. Xem docs/STRETCH.md."""
from __future__ import annotations

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

LAB = Path(__file__).resolve().parents[1]
if str(LAB) not in sys.path:
    sys.path.insert(0, str(LAB))

from lib.io import load_log, write_json  # noqa: E402


def _circular_mean_t_rel(t_rel: np.ndarray, period: float = 0.1) -> float:
    """Trung bình tuần hoàn cho t_rel trong [0, period) để tránh nhảy biên -180°/+180°."""
    phi = 2.0 * np.pi * (np.asarray(t_rel, float) / period)
    ang = float(np.arctan2(np.mean(np.sin(phi)), np.mean(np.cos(phi))))
    if ang < 0.0:
        ang += 2.0 * np.pi
    return float(period * ang / (2.0 * np.pi))


def lidar_wall_yaw_rate(log) -> tuple[np.ndarray, np.ndarray]:
    """Tính tốc độ quay yaw-rate (rad/s) chỉ từ các điểm tường LiDAR giữa các vòng quét liên tiếp."""
    L = log.lidar
    stamps = L["scan_stamp"]
    angles = []
    t_eff = []
    v_prev = None
    for s in range(len(stamps)):
        m = (L["scan_id"] == s) & (L["label"] == 0)
        P = L["points"][m]
        xy = P[:, :2] - P[:, :2].mean(axis=0)
        _, _, vt = np.linalg.svd(xy, full_matrices=False)
        v = vt[0]
        if v_prev is not None and float(np.dot(v, v_prev)) < 0.0:
            v = -v
        v_prev = v
        angles.append(float(np.arctan2(v[1], v[0])))
        t_eff.append(float(stamps[s]) + _circular_mean_t_rel(P[:, 3]))

    yaw_lidar = -np.unwrap(np.asarray(angles, float))
    t_arr = np.asarray(t_eff, float)
    w_lidar = np.diff(yaw_lidar) / np.diff(t_arr)
    t_mid = 0.5 * (t_arr[:-1] + t_arr[1:])
    return t_mid, w_lidar


def estimate_tau_xcorr(log, grid_ms: np.ndarray | None = None) -> dict:
    """Tìm τ làm chuỗi yaw-rate LiDAR khớp odom nhất (cả Pearson r cực đại lẫn RMSE cực tiểu)."""
    if grid_ms is None:
        grid_ms = np.arange(-50.0, 250.0 + 1e-9, 0.25)
    grid_ms = np.asarray(grid_ms, float)

    t_mid, w_lidar = lidar_wall_yaw_rate(log)
    t_o = np.asarray(log.odom["t"], float)
    w_o = np.gradient(np.unwrap(np.asarray(log.odom["yaw"], float)), t_o)

    keep = (t_mid - grid_ms.max() / 1000.0 >= t_o[0]) & (t_mid - grid_ms.min() / 1000.0 <= t_o[-1])
    t_eval = t_mid[keep]
    w_eval = w_lidar[keep]

    corrs = []
    rmses = []
    for tau_ms in grid_ms:
        w_o_interp = np.interp(t_eval - tau_ms / 1000.0, t_o, w_o)
        corrs.append(float(np.corrcoef(w_eval, w_o_interp)[0, 1]))
        rmses.append(float(np.sqrt(np.mean((w_eval - w_o_interp) ** 2))))

    idx_corr = int(np.argmax(corrs))
    idx_rmse = int(np.argmin(rmses))
    return {
        "grid_ms": grid_ms.tolist(),
        "corr": corrs,
        "rmse_rad_s": rmses,
        "tau_xcorr_ms": float(grid_ms[idx_corr]),
        "max_corr": float(corrs[idx_corr]),
        "tau_rmse_ms": float(grid_ms[idx_rmse]),
        "min_rmse_rad_s": float(rmses[idx_rmse]),
        "n_samples": int(t_eval.size),
        "t_mid": t_eval.tolist(),
        "w_lidar": w_eval.tolist(),
    }


def save_plot(log, res: dict, tau_cp5_ms: float | None, path: Path) -> None:
    t_eval = np.asarray(res["t_mid"], float)
    w_eval = np.asarray(res["w_lidar"], float)
    t_o = np.asarray(log.odom["t"], float)
    w_o = np.gradient(np.unwrap(np.asarray(log.odom["yaw"], float)), t_o)
    tau_est_s = res["tau_xcorr_ms"] / 1000.0

    fig, axes = plt.subplots(1, 2, figsize=(10, 3.6))
    ax0, ax1 = axes
    ax0.plot(res["grid_ms"], res["corr"], color="#2f6db5", lw=1.5, label="Pearson r(ω_LiDAR, ω_odom)")
    ax0.axvline(res["tau_xcorr_ms"], color="#d1495b", ls="--", lw=1.2,
                label=f"xcorr max = {res['tau_xcorr_ms']:.2f} ms")
    if tau_cp5_ms is not None:
        ax0.axvline(tau_cp5_ms, color="#3a9d5d", ls=":", lw=1.4,
                    label=f"CP5 estimate_tau = {tau_cp5_ms:.2f} ms")
    ax0.set_xlabel("τ thử (ms)")
    ax0.set_ylabel("Hệ số tương quan r")
    ax0.set_title("ST2 · Cross-correlation yaw-rate")
    ax0.legend(frameon=False, fontsize=8)

    m_s3 = t_eval >= 15.0
    ax1.plot(t_eval[m_s3] - tau_est_s, np.degrees(w_eval[m_s3]), color="#d1495b", lw=1.2,
             label="LiDAR (đã bù τ)")
    m_o = t_o >= 15.0
    ax1.plot(t_o[m_o], np.degrees(w_o[m_o]), color="#2f6db5", ls="--", lw=1.3, label="Odometry")
    ax1.set_xlabel("Thời gian (s)")
    ax1.set_ylabel("Tốc độ quay (°/s)")
    ax1.set_title("ST2 · Khớp tốc độ quay quanh S3 (không dùng camera)")
    ax1.legend(frameon=False, fontsize=8)

    for ax in axes:
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main() -> None:
    log = load_log(LAB / "data" / "my_log")
    res = estimate_tau_xcorr(log)

    cp5_path = LAB / "results" / "cp5_time.json"
    tau_cp5_ms = None
    if cp5_path.exists():
        import json
        tau_cp5_ms = float(json.loads(cp5_path.read_text(encoding="utf-8"))["tau_ms"])

    save_plot(log, res, tau_cp5_ms, LAB / "results" / "fig_stretch_ST2.png")
    out = {
        "mshv": log.meta.get("mshv"),
        "method": "wall_svd_yaw_rate_xcorr",
        "tau_xcorr_ms": res["tau_xcorr_ms"],
        "tau_rmse_ms": res["tau_rmse_ms"],
        "max_corr": res["max_corr"],
        "min_rmse_rad_s": res["min_rmse_rad_s"],
        "tau_cp5_ms": tau_cp5_ms,
        "diff_vs_cp5_ms": (res["tau_xcorr_ms"] - tau_cp5_ms) if tau_cp5_ms is not None else None,
        "n_samples": res["n_samples"],
    }
    write_json(LAB / "results" / "stretch_ST2.json", out)
    print(f"ST2: tau_xcorr={out['tau_xcorr_ms']:.2f} ms, cp5={tau_cp5_ms:.2f} ms, "
          f"diff={out['diff_vs_cp5_ms']:+.2f} ms, r={out['max_corr']:.5f}")


if __name__ == "__main__":
    main()
