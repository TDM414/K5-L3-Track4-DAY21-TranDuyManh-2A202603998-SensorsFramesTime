"""Stretch ST3: RMS tái chiếu so với sai số f khi bàn cờ phủ ít hoặc phủ đều ảnh. Xem docs/STRETCH.md."""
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

from lib.io import write_json  # noqa: E402

TRUE_FX = 800.0
TRUE_FY = 800.0
TRUE_CX = 640.0
TRUE_CY = 360.0
WIDTH = 1280
HEIGHT = 720


def rodrigues(rvec: np.ndarray) -> np.ndarray:
    """Vector quay (3,) → ma trận xoay 3×3."""
    theta = float(np.linalg.norm(rvec))
    if theta < 1e-12:
        return np.eye(3, dtype=float)
    k = rvec / theta
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]], dtype=float)
    return np.eye(3) + np.sin(theta) * K + (1.0 - np.cos(theta)) * (K @ K)


def board_points(nx: int = 8, ny: int = 6, square_m: float = 0.06) -> np.ndarray:
    """Toạ độ góc bàn cờ trong hệ mặt phẳng bàn cờ (z = 0), đặt tâm tại (0, 0, 0)."""
    xs = (np.arange(nx) - 0.5 * (nx - 1)) * square_m
    ys = (np.arange(ny) - 0.5 * (ny - 1)) * square_m
    gx, gy = np.meshgrid(xs, ys)
    return np.column_stack([gx.ravel(), gy.ravel(), np.zeros(nx * ny, dtype=float)])


def project_views(intr: np.ndarray, poses: np.ndarray, obj_pts: np.ndarray) -> np.ndarray:
    """Chiếu M tư thế bàn cờ lên pixel. intr = [fx, fy, cx, cy], poses (M, 6) = [rx, ry, rz, tx, ty, tz]."""
    fx, fy, cx, cy = intr
    out = []
    for pose in poses:
        R = rodrigues(pose[:3])
        P_C = obj_pts @ R.T + pose[3:]
        u = fx * (P_C[:, 0] / P_C[:, 2]) + cx
        v = fy * (P_C[:, 1] / P_C[:, 2]) + cy
        out.append(np.column_stack([u, v]))
    return np.asarray(out, dtype=float)


def sample_poses(mode: str, n_views: int, obj_pts: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    """Sinh n_views tư thế hợp lệ hoàn toàn trong khung ảnh 1280×720."""
    true_intr = np.array([TRUE_FX, TRUE_FY, TRUE_CX, TRUE_CY], dtype=float)
    poses = []
    while len(poses) < n_views:
        if mode == "center_only":
            rvec = rng.uniform([-0.10, -0.10, -0.25], [0.10, 0.10, 0.25])
            tz = rng.uniform(1.8, 2.2)
            tx = rng.uniform(-0.18, 0.18)
            ty = rng.uniform(-0.12, 0.12)
        elif mode == "full_coverage":
            rvec = rng.uniform([-0.55, -0.55, -0.60], [0.55, 0.55, 0.60])
            tz = rng.uniform(0.95, 2.40)
            tx = rng.uniform(-0.65 * tz, 0.65 * tz)
            ty = rng.uniform(-0.32 * tz, 0.32 * tz)
        else:
            raise ValueError(mode)

        pose = np.concatenate([rvec, [tx, ty, tz]])
        R = rodrigues(rvec)
        P_C = obj_pts @ R.T + pose[3:]
        if np.any(P_C[:, 2] <= 0.4):
            continue
        uv = project_views(true_intr, pose[None, :], obj_pts)[0]
        if mode == "center_only":
            in_box = (uv[:, 0] >= 440) & (uv[:, 0] <= 840) & (uv[:, 1] >= 220) & (uv[:, 1] <= 500)
        else:
            in_box = (uv[:, 0] >= 25) & (uv[:, 0] <= WIDTH - 25) & (uv[:, 1] >= 25) & (uv[:, 1] <= HEIGHT - 25)
        if np.all(in_box):
            poses.append(pose)
    return np.asarray(poses, dtype=float)


def fit_pinhole_lm(uv_obs: np.ndarray, obj_pts: np.ndarray, init_poses: np.ndarray,
                   init_intr: np.ndarray, max_iter: int = 35) -> tuple[np.ndarray, np.ndarray, float]:
    """Tối ưu Levenberg-Marquardt đồng thời nội tham số [fx, fy, cx, cy] và M tư thế."""
    m = len(init_poses)
    theta = np.concatenate([init_intr.astype(float), init_poses.ravel().astype(float)])
    obs_flat = uv_obs.ravel()

    def residual(vec: np.ndarray) -> np.ndarray:
        intr = vec[:4]
        poses = vec[4:].reshape(m, 6)
        return project_views(intr, poses, obj_pts).ravel() - obs_flat

    lam = 1e-3
    r = residual(theta)
    cost = float(np.dot(r, r))
    eps = 1e-6

    for _ in range(max_iter):
        J = np.zeros((r.size, theta.size), dtype=float)
        for j in range(theta.size):
            step = eps * max(1.0, abs(theta[j]))
            tp = theta.copy()
            tp[j] += step
            J[:, j] = (residual(tp) - r) / step

        H = J.T @ J
        g = J.T @ r
        diag = np.maximum(np.diag(H), 1e-6)
        delta = -np.linalg.solve(H + lam * np.diag(diag), g)
        if np.linalg.norm(delta) < 1e-7:
            break

        cand = theta + delta
        r_new = residual(cand)
        cost_new = float(np.dot(r_new, r_new))
        if cost_new < cost:
            theta, r, cost = cand, r_new, cost_new
            lam = max(lam * 0.3, 1e-7)
        else:
            lam = min(lam * 5.0, 1e6)

    rms_px = float(np.sqrt(np.mean(r ** 2) * 2.0))  # sqrt(mean(du^2 + dv^2))
    return theta[:4], theta[4:].reshape(m, 6), rms_px


def run_experiment(n_trials: int = 10, n_views: int = 12, noise_px: float = 0.5) -> dict:
    rng = np.random.default_rng(2026)
    obj_pts = board_points()
    true_intr = np.array([TRUE_FX, TRUE_FY, TRUE_CX, TRUE_CY], dtype=float)

    summary = {}
    sample_uv = {}
    for mode in ("center_only", "full_coverage"):
        trials = []
        for trial in range(n_trials):
            poses = sample_poses(mode, n_views, obj_pts, rng)
            uv_clean = project_views(true_intr, poses, obj_pts)
            uv_obs = uv_clean + rng.normal(0.0, noise_px, uv_clean.shape)
            if trial == 0:
                sample_uv[mode] = uv_obs.reshape(-1, 2)

            init_intr = true_intr + np.array([-60.0, -60.0, 15.0, -15.0])
            init_poses = poses.copy()
            init_poses[:, 3:] += rng.normal(0.0, 0.03, (n_views, 3))
            init_poses[:, :3] += rng.normal(0.0, 0.02, (n_views, 3))

            est_intr, _, rms_px = fit_pinhole_lm(uv_obs, obj_pts, init_poses, init_intr)
            trials.append({
                "fx_est": float(est_intr[0]),
                "fy_est": float(est_intr[1]),
                "cx_est": float(est_intr[2]),
                "cy_est": float(est_intr[3]),
                "err_fx_px": float(abs(est_intr[0] - TRUE_FX)),
                "err_fy_px": float(abs(est_intr[1] - TRUE_FY)),
                "err_f_mean_px": float(0.5 * (abs(est_intr[0] - TRUE_FX) + abs(est_intr[1] - TRUE_FY))),
                "reproj_rms_px": float(rms_px),
            })

        summary[mode] = {
            "n_trials": n_trials,
            "n_views": n_views,
            "noise_px": noise_px,
            "reproj_rms_mean_px": float(np.mean([t["reproj_rms_px"] for t in trials])),
            "err_f_mean_px": float(np.mean([t["err_f_mean_px"] for t in trials])),
            "err_f_max_px": float(np.max([t["err_f_mean_px"] for t in trials])),
            "fx_std_px": float(np.std([t["fx_est"] for t in trials])),
            "trials": trials,
        }
    return {"true_intrinsics": {"fx": TRUE_FX, "fy": TRUE_FY, "cx": TRUE_CX, "cy": TRUE_CY},
            "results": summary, "sample_uv": sample_uv}


def save_plot(exp: dict, path: Path) -> None:
    fig, axes = plt.subplots(1, 3, figsize=(11.5, 3.5))
    ax_c, ax_f, ax_bar = axes
    for ax, mode, title, col in (
        (ax_c, "center_only", "Chỉ ở vùng giữa ảnh", "#d1495b"),
        (ax_f, "full_coverage", "Phủ đều cả ảnh", "#2f6db5"),
    ):
        uv = exp["sample_uv"][mode]
        ax.scatter(uv[:, 0], uv[:, 1], s=4, alpha=0.6, color=col)
        ax.set_xlim(0, WIDTH)
        ax.set_ylim(HEIGHT, 0)
        ax.set_aspect("equal", adjustable="box")
        ax.set_title(title)
        ax.set_xlabel("u (px)")
        ax.set_ylabel("v (px)")

    modes = ["center_only", "full_coverage"]
    labels = ["Giữa ảnh", "Phủ đều"]
    rms_vals = [exp["results"][m]["reproj_rms_mean_px"] for m in modes]
    f_errs = [exp["results"][m]["err_f_mean_px"] for m in modes]

    x = np.arange(2)
    ax_bar.bar(x - 0.18, rms_vals, width=0.35, color="#3a9d5d", label="RMS tái chiếu (px)")
    ax_bar2 = ax_bar.twinx()
    ax_bar2.bar(x + 0.18, f_errs, width=0.35, color="#d1495b", label="Sai số |Δf| (px)")
    ax_bar.set_xticks(x, labels)
    ax_bar.set_ylabel("RMS tái chiếu (px)", color="#3a9d5d")
    ax_bar2.set_ylabel("Sai số tiêu cự |Δf| (px)", color="#d1495b")
    ax_bar.set_title("ST3 · RMS thấp chưa chắc f đúng")
    ax_bar.spines["top"].set_visible(False)
    ax_bar2.spines["top"].set_visible(False)
    for ax in (ax_c, ax_f):
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)

    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main() -> None:
    exp = run_experiment()
    save_plot(exp, LAB / "results" / "fig_stretch_ST3.png")
    out = {"true_intrinsics": exp["true_intrinsics"], "summary": exp["results"]}
    write_json(LAB / "results" / "stretch_ST3.json", out)
    c = exp["results"]["center_only"]
    f = exp["results"]["full_coverage"]
    print(f"ST3 center_only:   RMS={c['reproj_rms_mean_px']:.3f} px, |df|={c['err_f_mean_px']:.2f} px (max {c['err_f_max_px']:.2f})")
    print(f"ST3 full_coverage: RMS={f['reproj_rms_mean_px']:.3f} px, |df|={f['err_f_mean_px']:.2f} px (max {f['err_f_max_px']:.2f})")


if __name__ == "__main__":
    main()
