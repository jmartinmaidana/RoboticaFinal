#!/usr/bin/env python3
"""Genera figuras y métricas del informe a partir de los CSV de state_logger."""

import argparse
import csv
import json
import math
import re
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def load_csv(path):
    path = Path(path)
    with path.open(newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return {}
    data = {}
    for key in rows[0].keys():
        values = []
        for row in rows:
            raw = row.get(key, "")
            try:
                values.append(float(raw) if raw not in ("", None) else np.nan)
            except (TypeError, ValueError):
                values.append(np.nan)
        data[key] = np.array(values, dtype=float)
    return data


def wrap_angle(angle):
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def finite_pair(a, b):
    return np.isfinite(a) & np.isfinite(b)


def rmse(a, b):
    if a is None or b is None:
        return float("nan")
    mask = finite_pair(a, b)
    if not np.any(mask):
        return float("nan")
    return float(np.sqrt(np.mean((a[mask] - b[mask]) ** 2)))


def pos_errors(data, first, second):
    keys = [f"{first}_x", f"{first}_y", f"{second}_x", f"{second}_y"]
    if any(key not in data for key in keys):
        return None
    ax, ay = data[f"{first}_x"], data[f"{first}_y"]
    bx, by = data[f"{second}_x"], data[f"{second}_y"]
    mask = np.isfinite(ax) & np.isfinite(ay) & np.isfinite(bx) & np.isfinite(by)
    error = np.hypot(ax - bx, ay - by)
    error[~mask] = np.nan
    return error


def final_pose_error(data, x=0.0, y=0.0, source="gt"):
    if not has_series(data, f"{source}_x") or not has_series(data, f"{source}_y"):
        return float("nan")
    xs, ys = data[f"{source}_x"], data[f"{source}_y"]
    mask = np.isfinite(xs) & np.isfinite(ys)
    if not np.any(mask):
        return float("nan")
    idx = np.where(mask)[0][-1]
    return float(np.hypot(xs[idx] - x, ys[idx] - y))


def summarize(error):
    if error is None:
        return {
            "rmse": float("nan"), "mean": float("nan"), "mean_abs": float("nan"),
            "max": float("nan"), "max_abs": float("nan"), "final": float("nan"),
        }
    mask = np.isfinite(error)
    if not np.any(mask):
        return {
            "rmse": float("nan"), "mean": float("nan"), "mean_abs": float("nan"),
            "max": float("nan"), "max_abs": float("nan"), "final": float("nan"),
        }
    values = error[mask]
    return {
        "rmse": float(np.sqrt(np.mean(values ** 2))),
        "mean": float(np.mean(values)),
        "mean_abs": float(np.mean(np.abs(values))),
        "max": float(np.max(values)),
        "max_abs": float(np.max(np.abs(values))),
        "final": float(values[-1]),
    }


def axis_error(data, first, second, axis):
    keys = [f"{first}_{axis}", f"{second}_{axis}"]
    if any(key not in data for key in keys):
        return None
    error = data[keys[0]] - data[keys[1]]
    mask = np.isfinite(data[keys[0]]) & np.isfinite(data[keys[1]])
    error[~mask] = np.nan
    return error


def angle_errors(data, first, second):
    keys = [f"{first}_theta", f"{second}_theta"]
    if any(key not in data for key in keys):
        return None
    error = wrap_angle(data[keys[0]] - data[keys[1]])
    mask = np.isfinite(data[keys[0]]) & np.isfinite(data[keys[1]])
    error[~mask] = np.nan
    return error


def slice_active(data, start=None, end=None):
    if not data or "t" not in data:
        return data
    t = data["t"]
    mask = np.isfinite(t)
    if start is None or end is None:
        cmd_masks = []
        for key in ("cmd_vx", "cmd_vy", "cmd_w"):
            if key in data:
                cmd = data[key]
                cmd_masks.append(np.isfinite(cmd) & (np.abs(cmd) > 1e-9))
        if cmd_masks:
            active = np.logical_or.reduce(cmd_masks)
            indices = np.where(active & mask)[0]
            if indices.size:
                if start is None:
                    start = float(t[indices[0]])
                if end is None:
                    end = float(t[indices[-1]])
    if start is not None:
        mask &= t >= float(start)
    if end is not None:
        mask &= t <= float(end)
    if not np.any(mask):
        return data
    return {key: values[mask] for key, values in data.items()}


def command_segments(data):
    keys = ("cmd_vx", "cmd_vy", "cmd_w")
    if any(key not in data for key in keys):
        return []
    groups = {}
    for i in range(len(data["t"])):
        command = []
        for key in keys:
            value = data[key][i]
            if not np.isfinite(value):
                break
            command.append(round(float(value), 3))
        else:
            if any(abs(value) > 1e-9 for value in command):
                groups.setdefault(tuple(command), []).append(i)
    result = []
    for command, indices in groups.items():
        means = []
        for key in ("odom_vx", "odom_vy", "odom_w"):
            values = data.get(key)
            if values is None:
                means.append(float("nan"))
            else:
                selected = values[indices]
                selected = selected[np.isfinite(selected)]
                means.append(float(np.mean(selected)) if selected.size else float("nan"))
        result.append({
            "cmd": list(command),
            "odom_mean": means,
            "samples": len(indices),
        })
    return result


def save_figure(fig, fig_dir, name):
    fig.tight_layout()
    fig.savefig(Path(fig_dir) / name, bbox_inches="tight")
    plt.close(fig)


def has_series(data, key):
    return key in data and np.any(np.isfinite(data[key]))


def pick_real(data, command, gt_key, odom_key, real_source="odom"):
    if real_source == "odom" and has_series(data, odom_key):
        return data[odom_key], "odometría (encoders)"
    if real_source == "gt" and has_series(data, gt_key):
        return data[gt_key], "real (GT)"
    if has_series(data, odom_key):
        return data[odom_key], "odometría (encoders)"
    return command, "consigna"


def plot_cmd_vs_real(data, fig_dir, filename="cinematica_cmd_vs_real.pdf", real_source="odom"):
    if not has_series(data, "cmd_vx"):
        return False
    t = data["t"]
    fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
    specs = [
        ("v_x [m/s]", "cmd_vx", "gt_vx", "odom_vx"),
        ("v_y [m/s]", "cmd_vy", "gt_vy", "odom_vy"),
        (r"$\omega$ [rad/s]", "cmd_w", "gt_w", "odom_w"),
    ]
    for ax, (ylabel, cmd_key, gt_key, odom_key) in zip(axes, specs):
        cmd = data.get(cmd_key)
        real, real_label = pick_real(data, cmd, gt_key, odom_key, real_source)
        ax.plot(t, cmd, "--", label="consigna")
        ax.plot(t, real, label=real_label)
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="best", fontsize=8)
    axes[-1].set_xlabel("t [s]")
    save_figure(fig, fig_dir, filename)
    return True


def plot_odom_gt(data, fig_dir):
    if not has_series(data, "odom_x") or not has_series(data, "gt_x"):
        return False
    t = data["t"]
    error = pos_errors(data, "odom", "gt")
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.plot(data["gt_x"], data["gt_y"], label="GT")
    ax.plot(data["odom_x"], data["odom_y"], label="odometría")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.3)
    ax.legend()
    save_figure(fig, fig_dir, "odom_vs_gt_trayectoria.pdf")

    fig, ax = plt.subplots(figsize=(9, 4))
    ax.plot(t, error, label=r"$||\mathbf{p}_{odom} - \mathbf{p}_{gt}||$")
    ax.set_xlabel("t [s]")
    ax.set_ylabel("error [m]")
    ax.grid(True, alpha=0.3)
    ax.legend()
    save_figure(fig, fig_dir, "odom_vs_gt_error.pdf")

    fig, (ax_traj, ax_error) = plt.subplots(
        1, 2, figsize=(12, 5), gridspec_kw={"width_ratios": (1.0, 1.3)}
    )
    ax_traj.plot(data["gt_x"], data["gt_y"], label="GT")
    ax_traj.plot(data["odom_x"], data["odom_y"], label="odometría")
    ax_traj.set_xlabel("x [m]")
    ax_traj.set_ylabel("y [m]")
    ax_traj.set_aspect("equal", adjustable="datalim")
    ax_traj.grid(True, alpha=0.3)
    ax_traj.legend()
    ax_error.plot(t, error, label=r"$||\mathbf{p}_{odom} - \mathbf{p}_{gt}||$")
    ax_error.set_xlabel("t [s]")
    ax_error.set_ylabel("error [m]")
    ax_error.grid(True, alpha=0.3)
    ax_error.legend()
    save_figure(fig, fig_dir, "odom_vs_gt.pdf")
    return True


SWEEP_PATTERN = re.compile(
    r"KX(?P<kx>[0-9.]+)_KY(?P<ky>[0-9.]+)_KTH(?P<kth>[0-9.]+)_L(?P<l>[0-9.]+)"
)


def run_label(path):
    match = SWEEP_PATTERN.search(path.parent.name)
    if match:
        return (
            f"KX={match.group('kx')} KY={match.group('ky')} "
            f"KTH={match.group('kth')} L={match.group('l')}"
        )
    return path.parent.name


def plot_sweep(data_dir, fig_dir, metrics_dir):
    sweep_dir = Path(data_dir) / "sweep_1x1"
    runs = []
    for state_path in sorted(sweep_dir.glob("*/state.csv")):
        data = slice_active(load_csv(state_path))
        if not has_series(data, "gt_x") or not has_series(data, "goal_x"):
            continue
        error = pos_errors(data, "gt", "goal")
        summary = summarize(error)
        duration = (
            float(np.nanmax(data["t"]) - np.nanmin(data["t"]))
            if "t" in data and np.any(np.isfinite(data["t"]))
            else float("nan")
        )
        runs.append({
            "label": run_label(state_path),
            "folder": state_path.parent.name,
            "data": data,
            "rmse": summary["rmse"],
            "rmse_x": rmse(data["gt_x"], data["goal_x"]),
            "rmse_y": rmse(data["gt_y"], data["goal_y"]),
            "mean": summary["mean"],
            "max": summary["max"],
            "final": summary["final"],
            "final_pose": final_pose_error(data),
            "theta_rmse": rmse(
                wrap_angle(data["gt_theta"]),
                wrap_angle(data["goal_theta"]),
            ),
            "duration": duration,
        })

    if not runs:
        return []

    fig, ax = plt.subplots(figsize=(8, 8))
    for run in runs:
        data = run["data"]
        ax.plot(data["gt_x"], data["gt_y"], alpha=0.55, label=run["label"])
    goal = runs[0]["data"]
    ax.plot(goal["goal_x"], goal["goal_y"], "k--", linewidth=2, label="objetivo")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=6, loc="best")
    save_figure(fig, fig_dir, "control_K_trayectorias.pdf")

    names = [run["label"] for run in runs]
    positions = np.arange(len(runs))
    width = 0.38
    fig, ax = plt.subplots(figsize=(10, 5))
    ax.bar(positions - width / 2, [run["rmse"] for run in runs], width, label="RMSE posición")
    ax.bar(positions + width / 2, [run["theta_rmse"] for run in runs], width, label="RMSE orientación")
    ax.set_xticks(positions)
    ax.set_xticklabels(names, rotation=35, ha="right", fontsize=7)
    ax.set_ylabel("error")
    ax.grid(True, axis="y", alpha=0.3)
    ax.legend()
    save_figure(fig, fig_dir, "control_K_rmse.pdf")

    selected = next(
        (run for run in runs if run["folder"] == "KX0.6_KY0.6_KTH3.0_L0.1"),
        None,
    )
    if selected is not None:
        plot_final(
            selected["data"],
            fig_dir,
            prefix="control_K06",
            with_commands=True,
        )

    out = Path(metrics_dir) / "barrido_K.csv"
    with out.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "carpeta", "etiqueta", "rmse_x_m", "rmse_y_m",
            "rmse_pos_m", "mean_pos_m", "max_pos_m", "tracking_final_m",
            "final_pose_m", "rmse_theta_rad", "duration_s",
        ])
        for run in runs:
            writer.writerow([
                run["folder"], run["label"], f"{run['rmse_x']:.4f}",
                f"{run['rmse_y']:.4f}", f"{run['rmse']:.4f}",
                f"{run['mean']:.4f}", f"{run['max']:.4f}",
                f"{run['final']:.4f}", f"{run['final_pose']:.4f}",
                f"{run['theta_rmse']:.4f}", f"{run['duration']:.2f}",
            ])
    return runs


def plot_ekf(data, fig_dir):
    if not has_series(data, "gt_x"):
        return {}
    fig, ax = plt.subplots(figsize=(7, 7))
    if has_series(data, "gt_x"):
        ax.plot(data["gt_x"], data["gt_y"], label="GT")
    if has_series(data, "odom_x"):
        ax.plot(data["odom_x"], data["odom_y"], label="odometría")
    if has_series(data, "ekf_x"):
        ax.plot(data["ekf_x"], data["ekf_y"], label="EKF")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.3)
    ax.legend()
    save_figure(fig, fig_dir, "ekf_vs_odom_vs_gt.pdf")

    t = data["t"]
    fig, ax = plt.subplots(figsize=(9, 4))
    for name, label in (("odom", "odometría"), ("ekf", "EKF")):
        error = pos_errors(data, name, "gt")
        if error is not None:
            ax.plot(t, error, label=label)
    ax.set_xlabel("t [s]")
    ax.set_ylabel("error de posición [m]")
    ax.grid(True, alpha=0.3)
    ax.legend()
    save_figure(fig, fig_dir, "ekf_error.pdf")

    if has_series(data, "cov_xx"):
        fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
        specs = [("cov_xx", r"$\sigma_x$ [m]"), ("cov_yy", r"$\sigma_y$ [m]"), ("cov_tt", r"$\sigma_\theta$ [rad]")]
        for ax, (key, ylabel) in zip(axes, specs):
            ax.plot(t, np.sqrt(np.maximum(data[key], 0.0)))
            ax.set_ylabel(ylabel)
            ax.grid(True, alpha=0.3)
        axes[-1].set_xlabel("t [s]")
        save_figure(fig, fig_dir, "ekf_covarianza.pdf")

    return {
        "odom_rmse": summarize(pos_errors(data, "odom", "gt"))["rmse"],
        "ekf_rmse": summarize(pos_errors(data, "ekf", "gt"))["rmse"],
        "odom": summarize(pos_errors(data, "odom", "gt")),
        "ekf": summarize(pos_errors(data, "ekf", "gt")),
        "theta_rmse_odom": rmse(
            wrap_angle(data.get("odom_theta", np.array([np.nan]))),
            wrap_angle(data.get("gt_theta", np.array([np.nan]))),
        ),
        "theta_rmse_ekf": rmse(
            wrap_angle(data.get("ekf_theta", np.array([np.nan]))),
            wrap_angle(data.get("gt_theta", np.array([np.nan]))),
        ),
    }


def plot_final(data, fig_dir, prefix="final", with_commands=True):
    if not has_series(data, "gt_x"):
        return {}
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.plot(data["gt_x"], data["gt_y"], label="GT")
    if has_series(data, "goal_x"):
        ax.plot(data["goal_x"], data["goal_y"], "r--", label="objetivo")
    if has_series(data, "ekf_x"):
        ax.plot(data["ekf_x"], data["ekf_y"], label="EKF")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.3)
    ax.legend()
    save_figure(fig, fig_dir, f"{prefix}_trayectoria.pdf")

    if with_commands and has_series(data, "cmd_vx"):
        t = data["t"]
        fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
        for ax, (key, ylabel) in zip(
            axes,
            [("cmd_vx", "v_x [m/s]"), ("cmd_vy", "v_y [m/s]"), ("cmd_w", r"$\omega$ [rad/s]")],
        ):
            ax.plot(t, data[key])
            ax.set_ylabel(ylabel)
            ax.grid(True, alpha=0.3)
        axes[-1].set_xlabel("t [s]")
        save_figure(fig, fig_dir, f"{prefix}_comandos.pdf")

    error = pos_errors(data, "gt", "goal")
    if error is not None:
        fig, ax = plt.subplots(figsize=(9, 4))
        ax.plot(data["t"], error)
        ax.set_xlabel("t [s]")
        ax.set_ylabel("error al objetivo [m]")
        ax.grid(True, alpha=0.3)
        save_figure(fig, fig_dir, f"{prefix}_error.pdf")

    summary = summarize(error)
    final_pose = final_pose_error(data)
    return {
        "tracking": summary,
        "final_error": summary["final"],
        "final_cm": summary["final"] * 100.0,
        "final_pose_error": final_pose,
        "final_pose_cm": final_pose * 100.0,
    }


def main():
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", default=str(root / "volume" / "Experimentos"))
    parser.add_argument("--fig-dir", default=str(root / "Informe" / "figuras"))
    parser.add_argument("--metrics-dir", default=str(root / "Informe" / "metricas"))
    parser.add_argument("--e1-start", type=float, default=None)
    parser.add_argument("--e1-end", type=float, default=None)
    args = parser.parse_args()

    data_dir = Path(args.data_dir)
    fig_dir = Path(args.fig_dir)
    metrics_dir = Path(args.metrics_dir)
    fig_dir.mkdir(parents=True, exist_ok=True)
    metrics_dir.mkdir(parents=True, exist_ok=True)

    summary = {}
    generated = []
    e1 = data_dir / "E1_velocidades" / "state.csv"
    if e1.exists():
        data = slice_active(load_csv(e1), args.e1_start, args.e1_end)
        e1_errors = pos_errors(data, "odom", "gt")
        if plot_cmd_vs_real(data, fig_dir):
            generated.append("E1")
        if plot_odom_gt(data, fig_dir):
            generated.append("E1 odometría")
        t = data.get("t", np.array([]))
        summary["E1"] = {
            "window": {
                "start": float(np.nanmin(t)) if t.size else float("nan"),
                "end": float(np.nanmax(t)) if t.size else float("nan"),
            },
            "position_error": summarize(e1_errors),
            "x_error": summarize(axis_error(data, "gt", "odom", "x")),
            "y_error": summarize(axis_error(data, "gt", "odom", "y")),
            "theta_error": summarize(angle_errors(data, "gt", "odom")),
            "command_segments": command_segments(data),
        }
    else:
        print(f"Falta {e1}")

    e3 = data_dir / "E3_ekf_manual" / "state.csv"
    if e3.exists():
        summary["E3"] = plot_ekf(load_csv(e3), fig_dir)
        generated.append("E3")
    else:
        print(f"Falta {e3}")

    sweep = plot_sweep(data_dir, fig_dir, metrics_dir)
    if sweep:
        generated.append(f"barrido K ({len(sweep)} corridas)")

    e2_final = data_dir / "E2_final_odom" / "state.csv"
    if e2_final.exists():
        data = load_csv(e2_final)
        if plot_cmd_vs_real(data, fig_dir, "control_velocidades.pdf"):
            generated.append("E2 final")
        e2_final_metrics = plot_final(
            data, fig_dir, prefix="control", with_commands=False
        )
        summary["E2_final"] = {
            "odom_vs_gt": summarize(pos_errors(data, "odom", "gt")),
            "tracking": e2_final_metrics.get("tracking", {}),
            "final_pose_error": e2_final_metrics.get("final_pose_error", float("nan")),
            "final_pose_cm": e2_final_metrics.get("final_pose_cm", float("nan")),
        }
    else:
        print(f"Falta {e2_final}")

    e3b = data_dir / "E3b_final_ekf" / "state.csv"
    if e3b.exists():
        summary["E3b"] = plot_final(load_csv(e3b), fig_dir)
        generated.append("E3b")
    else:
        print(f"Falta {data_dir / 'E3b_final_ekf' / 'state.csv'}")

    (metrics_dir / "metrics.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False)
    )
    print("Generado:", ", ".join(generated) if generated else "sin datos")
    print(f"Métricas: {metrics_dir / 'metrics.json'}")


if __name__ == "__main__":
    main()
