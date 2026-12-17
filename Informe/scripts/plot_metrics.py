#!/usr/bin/env python3
"""Genera las figuras y métricas E1 del informe a partir de los CSV de state_logger."""

import argparse
import csv
import json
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


def pick_real(data, command, odom_key):
    if has_series(data, odom_key):
        return data[odom_key], "odometría (encoders)"
    return command, "consigna"


def plot_cmd_vs_real(data, fig_dir, filename="cinematica_cmd_vs_real.pdf"):
    if not has_series(data, "cmd_vx"):
        return False
    t = data["t"]
    fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
    specs = [
        ("v_x [m/s]", "cmd_vx", "odom_vx"),
        ("v_y [m/s]", "cmd_vy", "odom_vy"),
        (r"$\omega$ [rad/s]", "cmd_w", "odom_w"),
    ]
    for ax, (ylabel, cmd_key, odom_key) in zip(axes, specs):
        cmd = data.get(cmd_key)
        real, real_label = pick_real(data, cmd, odom_key)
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

    (metrics_dir / "metrics.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False)
    )
    print("Generado:", ", ".join(generated) if generated else "sin datos")
    print(f"Métricas: {metrics_dir / 'metrics.json'}")


if __name__ == "__main__":
    main()
