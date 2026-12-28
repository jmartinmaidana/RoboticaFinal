#!/usr/bin/env python3
"""Genera las figuras y métricas E1, E2, E3 y E4 del informe a partir de los CSV."""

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


E2_LINEAR_RUNS = (
    {
        "name": "E2_K04_K04_KTH25",
        "params": {"KX": 0.4, "KY": 0.4, "KTH": 2.5},
        "color": "#9467bd",
    },
    {
        "name": "E2_K05_K05_KTH25",
        "params": {"KX": 0.5, "KY": 0.5, "KTH": 2.5},
        "color": "#1f77b4",
    },
    {
        "name": "E2_K07_K07_KTH25",
        "params": {"KX": 0.7, "KY": 0.7, "KTH": 2.5},
        "color": "#d95f02",
    },
    {
        "name": "E2_K09_K09_KTH25",
        "params": {"KX": 0.9, "KY": 0.9, "KTH": 2.5},
        "color": "#2ca02c",
    },
)
E2_ANGULAR_RUNS = (
    {
        "name": "E2_K04_K04_KTH15",
        "params": {"KX": 0.4, "KY": 0.4, "KTH": 1.5},
        "color": "#8c564b",
    },
    {
        "name": "E2_K04_K04_KTH25",
        "params": {"KX": 0.4, "KY": 0.4, "KTH": 2.5},
        "color": "#1f77b4",
    },
    {
        "name": "E2_K04_K04_KTH30",
        "params": {"KX": 0.4, "KY": 0.4, "KTH": 3.0},
        "color": "#9467bd",
    },
    {
        "name": "E2_K04_K04_KTH40",
        "params": {"KX": 0.4, "KY": 0.4, "KTH": 4.0},
        "color": "#2ca02c",
    },
)
E2_FIELDS = (
    "t", "cmd_vx", "cmd_vy", "cmd_w",
    "goal_x", "goal_y", "goal_theta",
    "gt_x", "gt_y", "gt_theta",
    "odom_x", "odom_y", "odom_theta",
)


def run_label(run):
    p = run["params"]
    return (
        rf"$K_X=K_Y={p['KX']:g}$, $K_\theta={p['KTH']:g}$"
    )


def load_e2_state(path):
    path = Path(path)
    rows_by_t = {}
    with path.open(newline="") as f:
        for row in csv.DictReader(f):
            if any(row.get(key, "").strip() == "" for key in E2_FIELDS):
                continue
            try:
                values = {key: float(row[key]) for key in E2_FIELDS}
            except (TypeError, ValueError):
                continue
            if not all(np.isfinite(value) for value in values.values()):
                continue
            rows_by_t[round(values["t"], 6)] = values
    if not rows_by_t:
        return {}
    ordered = [rows_by_t[t] for t in sorted(rows_by_t)]
    return {
        key: np.array([row[key] for row in ordered], dtype=float)
        for key in E2_FIELDS
    }


def load_e2_runs(data_dir, cases):
    runs = []
    for case in cases:
        state_path = Path(data_dir) / case["name"] / "state.csv"
        if not state_path.exists():
            continue
        data = load_e2_state(state_path)
        if data:
            runs.append({**case, "full": data})
    return runs


def analyze_e2_run(run):
    active = slice_active(run["full"])
    t = active["t"]
    t_start, t_end = float(t[0]), float(t[-1])
    cross = cross_track_error(active["gt_x"], active["gt_y"])
    angular = angle_errors(active, "gt", "goal")
    if angular is not None:
        angular = np.abs(angular)
    final_origin = float(np.hypot(active["gt_x"][-1], active["gt_y"][-1]))
    return {
        "params": run["params"],
        "lookahead": 0.1,
        "window": {"start": t_start, "end": t_end},
        "duration": t_end - t_start,
        "cross_track_error": summarize(cross),
        "angular_error": summarize(angular),
        "final_origin_distance": final_origin,
    }


def plot_e2_trajectory(runs, fig_dir, filename="e2_trayectorias.pdf"):
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.plot(
        [0, -2, -2, 0, 0], [0, 0, -2, -2, 0],
        color="black", linestyle="--", linewidth=1.6,
        label="Trayectoria deseada (setpoint)",
    )
    for run in runs:
        data = slice_active(run["full"])
        ax.plot(
            data["gt_x"], data["gt_y"], color=run["color"],
            linewidth=1.25, label=f"GT {run_label(run)}",
        )
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8, loc="best")
    save_figure(fig, fig_dir, filename)


def plot_e2_commands(runs, fig_dir):
    fig, axes = plt.subplots(3, 1, figsize=(7.5, 8.4), sharex=True)
    for row, (key, ylabel) in enumerate((
        ("cmd_vx", r"$v_x$ comandada [m/s]"),
        ("cmd_vy", r"$v_y$ comandada [m/s]"),
        ("cmd_w", r"$\omega$ comandada [rad/s]"),
    )):
        ax = axes[row]
        for run in runs:
            data = slice_active(run["full"])
            tau = data["t"] - data["t"][0]
            ax.plot(tau, data[key], color=run["color"], linewidth=0.85,
                    label=run_label(run))
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
        ax.axhline(0.0, color="0.7", linewidth=0.6)
        if row == 0:
            ax.legend(fontsize=8, loc="best", ncol=3)
    axes[2].set_xlabel(
        "Tiempo desde el inicio del movimiento [s]"
    )
    save_figure(fig, fig_dir, "e2_velocidades_comandadas.pdf")


E3_NAME = "E3_secuencia_abierta"
E3_COLORS = {
    "gt": "black",
    "odom": "#d95f02",
    "ekf": "#1f77b4",
}
E3_KEYS = (
    "t", "cmd_vx", "cmd_vy", "cmd_w",
    "gt_x", "gt_y", "gt_theta",
    "odom_x", "odom_y", "odom_theta",
    "ekf_x", "ekf_y", "ekf_theta",
)


def load_e3_run(data_dir):
    state_path = Path(data_dir) / E3_NAME / "state.csv"
    if not state_path.exists():
        return None
    raw = load_csv(state_path)
    if not raw:
        return None
    data = slice_active(raw)
    mask = np.isfinite(data.get("t", np.array([])))
    for key in E3_KEYS:
        values = data.get(key)
        if values is None:
            return None
        mask &= np.isfinite(values)
    if not np.any(mask):
        return None
    return {
        "name": E3_NAME,
        "data": {key: values[mask] for key, values in data.items()},
    }


def improvement_percent(odom, ekf, field):
    reference = odom.get(field, float("nan"))
    if not np.isfinite(reference) or reference == 0.0:
        return float("nan")
    return float((reference - ekf.get(field, float("nan"))) / reference * 100.0)


def analyze_e3_run(run):
    data = run["data"]
    t = data["t"]
    pos_odom = pos_errors(data, "odom", "gt")
    pos_ekf = pos_errors(data, "ekf", "gt")
    theta_odom = angle_errors(data, "odom", "gt")
    theta_ekf = angle_errors(data, "ekf", "gt")
    pos_odom_summary = summarize(pos_odom)
    pos_ekf_summary = summarize(pos_ekf)
    theta_odom_summary = summarize(theta_odom)
    theta_ekf_summary = summarize(theta_ekf)
    command = {}
    for key in ("cmd_vx", "cmd_vy", "cmd_w"):
        values = data.get(key)
        command[key] = (
            float(np.nanmean(values)) if values is not None else float("nan")
        )
    return {
        "name": run["name"],
        "window": {"start": float(t[0]), "end": float(t[-1])},
        "duration": float(t[-1] - t[0]),
        "path_length": float(
            np.sum(np.hypot(np.diff(data["gt_x"]), np.diff(data["gt_y"])))
        ),
        "command": command,
        "position_error": {
            "odometry": pos_odom_summary,
            "ekf": pos_ekf_summary,
        },
        "theta_error": {
            "odometry": theta_odom_summary,
            "ekf": theta_ekf_summary,
        },
        "improvement": {
            "position_rmse_pct": improvement_percent(
                pos_odom_summary, pos_ekf_summary, "rmse"
            ),
            "position_final_pct": improvement_percent(
                pos_odom_summary, pos_ekf_summary, "final"
            ),
            "theta_rmse_pct": improvement_percent(
                theta_odom_summary, theta_ekf_summary, "rmse"
            ),
        },
    }


def plot_e3_trajectory(run, fig_dir):
    data = run["data"]
    tau = data["t"] - data["t"][0]
    lap_duration = 24.0
    first_lap_start = 8.0
    fig, axes = plt.subplots(
        2, 2, figsize=(8.5, 8.5), sharex=True, sharey=True
    )
    for index, ax in enumerate(axes.flat):
        start = first_lap_start + index * lap_duration
        end = start + lap_duration
        mask = (tau >= start) & (tau <= end)
        if not np.any(mask):
            continue
        ax.plot(
            data["gt_x"][mask], data["gt_y"][mask],
            color=E3_COLORS["gt"], linewidth=2.0, label="Ground truth",
            zorder=3,
        )
        ax.plot(
            data["odom_x"][mask], data["odom_y"][mask],
            color=E3_COLORS["odom"], linestyle="--", linewidth=1.2,
            label="Odometría", zorder=2,
        )
        ax.plot(
            data["ekf_x"][mask], data["ekf_y"][mask],
            color=E3_COLORS["ekf"], linewidth=1.3, label="EKF",
            zorder=4,
        )
        ax.set_title(f"Vuelta {index + 1}", fontsize=10)
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlim(-1.44, -0.16)
        ax.set_ylim(-1.44, -0.16)
        ax.grid(True, alpha=0.3)
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(
        handles, labels, loc="upper center", ncol=3,
        bbox_to_anchor=(0.5, 1.01), fontsize=9, frameon=False,
    )
    fig.supxlabel("x [m]")
    fig.supylabel("y [m]")
    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.97))
    save_figure(fig, fig_dir, "e3_trayectoria.pdf")


def plot_e3_pose_time(run, fig_dir):
    data = run["data"]
    tau = data["t"] - data["t"][0]
    fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
    specs = (
        ("x [m]", "x"),
        ("y [m]", "y"),
        (r"$\theta$ [rad]", "theta"),
    )
    for ax, (ylabel, axis) in zip(axes, specs):
        ax.plot(
            tau, data[f"gt_{axis}"], color=E3_COLORS["gt"],
            linewidth=1.5, label="Ground truth",
        )
        ax.plot(
            tau, data[f"odom_{axis}"], color=E3_COLORS["odom"],
            linestyle="--", linewidth=1.1, label="Odometría",
        )
        ax.plot(
            tau, data[f"ekf_{axis}"], color=E3_COLORS["ekf"],
            linewidth=1.1, label="EKF",
        )
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
        if axis == "x":
            ax.legend(fontsize=8, loc="best", ncol=3)
    axes[-1].set_xlabel("Tiempo desde el inicio del movimiento [s]")
    save_figure(fig, fig_dir, "e3_pose_tiempo.pdf")


def plot_e3_errors(run, fig_dir):
    data = run["data"]
    tau = data["t"] - data["t"][0]
    fig, (ax_pos, ax_ang) = plt.subplots(1, 2, figsize=(11, 3.8))
    ax_pos.plot(
        tau, pos_errors(data, "odom", "gt"),
        color=E3_COLORS["odom"], linestyle="--", linewidth=1.2,
        label="Odometría",
    )
    ax_pos.plot(
        tau, pos_errors(data, "ekf", "gt"),
        color=E3_COLORS["ekf"], linewidth=1.2, label="EKF",
    )
    ax_pos.set_xlabel("Tiempo desde el inicio del movimiento [s]")
    ax_pos.set_ylabel("Error de posición [m]")
    ax_pos.grid(True, alpha=0.3)
    ax_pos.legend(fontsize=8, loc="best")
    theta_odom = angle_errors(data, "odom", "gt")
    theta_ekf = angle_errors(data, "ekf", "gt")
    if theta_odom is not None:
        ax_ang.plot(
            tau, np.degrees(np.abs(theta_odom)),
            color=E3_COLORS["odom"], linestyle="--", linewidth=1.2,
            label="Odometría",
        )
    if theta_ekf is not None:
        ax_ang.plot(
            tau, np.degrees(np.abs(theta_ekf)),
            color=E3_COLORS["ekf"], linewidth=1.2, label="EKF",
        )
    ax_ang.set_xlabel("Tiempo desde el inicio del movimiento [s]")
    ax_ang.set_ylabel("Error angular [°]")
    ax_ang.grid(True, alpha=0.3)
    ax_ang.legend(fontsize=8, loc="best")
    save_figure(fig, fig_dir, "e3_errores.pdf")



E4_NAME = "E4_ekf_K04_KTH30"
E4_COLORS = {
    "ideal": "black",
    "gt": "#222222",
    "ekf": "#1f77b4",
    "odom": "#d95f02",
}
IDEAL_SQUARE = np.array([
    [0.0, 0.0],
    [-2.0, 0.0],
    [-2.0, -2.0],
    [0.0, -2.0],
    [0.0, 0.0],
])
E4_REQUIRED = (
    "t", "cmd_vx", "cmd_vy", "cmd_w",
    "goal_x", "goal_y", "goal_theta",
    "gt_x", "gt_y", "gt_theta",
    "odom_x", "odom_y", "odom_theta",
    "ekf_x", "ekf_y", "ekf_theta",
    "cov_xx", "cov_xy", "cov_yy", "cov_tt",
)


def cross_track_error(x, y):
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    best = np.full(x.shape, np.inf)
    for start, end in zip(IDEAL_SQUARE[:-1], IDEAL_SQUARE[1:]):
        dx, dy = end - start
        length2 = dx * dx + dy * dy
        if length2 == 0.0:
            dist = np.hypot(x - start[0], y - start[1])
        else:
            t = np.clip(
                ((x - start[0]) * dx + (y - start[1]) * dy) / length2,
                0.0, 1.0,
            )
            dist = np.hypot(x - (start[0] + t * dx),
                            y - (start[1] + t * dy))
        best = np.minimum(best, dist)
    return best


def path_length(x, y):
    return float(np.sum(np.hypot(np.diff(x), np.diff(y))))


def covariance_summary(data):
    cov_xx = data["cov_xx"]
    cov_xy = data["cov_xy"]
    cov_yy = data["cov_yy"]
    mask = (
        np.isfinite(cov_xx) & np.isfinite(cov_xy) & np.isfinite(cov_yy)
    )
    if not np.any(mask):
        return {}
    t = data["t"][mask]
    cxx = cov_xx[mask]
    cxy = cov_xy[mask]
    cyy = cov_yy[mask]
    trace = cxx + cyy
    det = cxx * cyy - cxy * cxy
    disc = np.sqrt(np.maximum(0.0, trace * trace - 4.0 * det))
    major = np.sqrt(np.maximum(0.0, 0.5 * (trace + disc)))
    minor = np.sqrt(np.maximum(0.0, 0.5 * (trace - disc)))
    area = np.pi * np.sqrt(np.maximum(0.0, det))
    idx = int(np.nanargmax(major))
    return {
        "major_semiaxis": {
            "max": float(np.nanmax(major)),
            "median": float(np.nanmedian(major)),
            "final": float(major[-1]),
            "max_time": float(t[idx]),
            "max_time_elapsed": float(t[idx] - t[0]),
        },
        "minor_semiaxis": {
            "max": float(np.nanmax(minor)),
            "median": float(np.nanmedian(minor)),
            "final": float(minor[-1]),
        },
        "area": {
            "max": float(np.nanmax(area)),
            "median": float(np.nanmedian(area)),
            "final": float(area[-1]),
        },
        "cov_xx": {
            "max": float(np.nanmax(cxx)),
            "median": float(np.nanmedian(cxx)),
            "final": float(cxx[-1]),
        },
    }


def load_e4_run(data_dir):
    state_path = Path(data_dir) / E4_NAME / "state.csv"
    if not state_path.exists():
        return None
    raw = load_csv(state_path)
    if not raw:
        return None
    data = slice_active(raw)
    if not data:
        return None
    mask = np.zeros(len(data.get("t", [])), dtype=bool)
    for key in ("cmd_vx", "cmd_vy", "cmd_w"):
        values = data.get(key)
        if values is not None:
            mask |= np.isfinite(values) & (np.abs(values) > 1e-9)
    for key in E4_REQUIRED:
        values = data.get(key)
        if values is None:
            return None
        mask &= np.isfinite(values)
    if not np.any(mask):
        return None
    return {
        "name": E4_NAME,
        "params": {"KX": 0.4, "KY": 0.4, "KTH": 3.0},
        "lookahead": 0.1,
        "data": {key: values[mask] for key, values in data.items()},
    }


def analyze_e4_baseline(data_dir):
    baseline_path = Path(data_dir) / "E2_K04_K04_KTH30" / "state.csv"
    if not baseline_path.exists():
        return None
    raw = load_e2_state(baseline_path)
    if not raw:
        return None
    data = slice_active(raw)
    if not data:
        return None
    t = data["t"]
    gt_x, gt_y = data["gt_x"], data["gt_y"]
    cross = cross_track_error(gt_x, gt_y)
    return {
        "name": "E2_K04_K04_KTH30",
        "window": {"start": float(t[0]), "end": float(t[-1])},
        "duration": float(t[-1] - t[0]),
        "path_length": path_length(gt_x, gt_y),
        "cross_track_error": summarize(cross),
        "final_origin_error": float(np.hypot(gt_x[-1], gt_y[-1])),
        "position_error": {
            "odometry": summarize(pos_errors(data, "odom", "gt")),
        },
    }


def analyze_e4_run(run, data_dir):
    data = run["data"]
    t = data["t"]
    gt_x, gt_y = data["gt_x"], data["gt_y"]
    cross = cross_track_error(gt_x, gt_y)
    pos_odom = summarize(pos_errors(data, "odom", "gt"))
    pos_ekf = summarize(pos_errors(data, "ekf", "gt"))
    theta_odom = summarize(angle_errors(data, "odom", "gt"))
    theta_ekf = summarize(angle_errors(data, "ekf", "gt"))
    final_gt_x, final_gt_y = float(gt_x[-1]), float(gt_y[-1])
    final_ekf_x, final_ekf_y = float(data["ekf_x"][-1]), float(data["ekf_y"][-1])
    return {
        "name": run["name"],
        "feedback_source": "ekf",
        "params": run["params"],
        "lookahead": run["lookahead"],
        "window": {"start": float(t[0]), "end": float(t[-1])},
        "duration": float(t[-1] - t[0]),
        "path_length": path_length(gt_x, gt_y),
        "desired_path": {
            "cross_track_error": summarize(cross),
        },
        "position_error": {
            "odometry": pos_odom,
            "ekf": pos_ekf,
        },
        "theta_error": {
            "odometry": theta_odom,
            "ekf": theta_ekf,
        },
        "final_position": {
            "gt": {
                "x": final_gt_x,
                "y": final_gt_y,
                "error_to_origin": float(np.hypot(final_gt_x, final_gt_y)),
            },
            "ekf": {
                "x": final_ekf_x,
                "y": final_ekf_y,
                "error_to_origin": float(np.hypot(final_ekf_x, final_ekf_y)),
            },
        },
        "covariance": covariance_summary(data),
        "improvement": {
            "ekf_position_rmse_vs_odom_pct": improvement_percent(
                pos_odom, pos_ekf, "rmse"
            ),
            "ekf_position_mean_vs_odom_pct": improvement_percent(
                pos_odom, pos_ekf, "mean_abs"
            ),
            "ekf_theta_rmse_vs_odom_pct": improvement_percent(
                theta_odom, theta_ekf, "rmse"
            ),
        },
        "baseline_odometry_E2": analyze_e4_baseline(data_dir),
    }


def plot_e4_trajectory(run, fig_dir):
    data = run["data"]
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.plot(
        IDEAL_SQUARE[:, 0], IDEAL_SQUARE[:, 1],
        color=E4_COLORS["ideal"], linestyle="--", linewidth=1.6,
        label="Trayectoria deseada",
    )
    ax.plot(
        data["gt_x"], data["gt_y"], color=E4_COLORS["gt"],
        linewidth=1.7, label="GT",
    )
    ax.plot(
        data["ekf_x"], data["ekf_y"], color=E4_COLORS["ekf"],
        linewidth=1.3, label="EKF",
    )
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlim(-2.25, 0.25)
    ax.set_ylim(-2.25, 0.25)
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8, loc="best")
    save_figure(fig, fig_dir, "e4_trayectoria.pdf")


def plot_e4_errors(run, fig_dir):
    data = run["data"]
    tau = data["t"] - data["t"][0]
    cross = cross_track_error(data["gt_x"], data["gt_y"])
    fig, axes = plt.subplots(3, 1, figsize=(7.6, 8.4), sharex=True)
    axes[0].plot(tau, cross * 100.0, color=E4_COLORS["gt"], linewidth=1.1)
    axes[0].set_ylabel("Error transversal [cm]")
    axes[0].grid(True, alpha=0.3)
    axes[0].set_title("Error respecto de la trayectoria deseada")

    axes[1].plot(
        tau, pos_errors(data, "odom", "gt") * 100.0,
        color=E4_COLORS["odom"], linestyle="--", linewidth=1.1,
        label="Odometría",
    )
    axes[1].plot(
        tau, pos_errors(data, "ekf", "gt") * 100.0,
        color=E4_COLORS["ekf"], linewidth=1.1, label="EKF",
    )
    axes[1].set_ylabel("Error de posición [cm]")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(fontsize=8, loc="best")
    axes[1].set_title("Error de posición contra ground truth")

    theta_odom = angle_errors(data, "odom", "gt")
    theta_ekf = angle_errors(data, "ekf", "gt")
    axes[2].plot(
        tau, np.degrees(np.abs(theta_odom)),
        color=E4_COLORS["odom"], linestyle="--", linewidth=1.1,
        label="Odometría",
    )
    axes[2].plot(
        tau, np.degrees(np.abs(theta_ekf)),
        color=E4_COLORS["ekf"], linewidth=1.1, label="EKF",
    )
    axes[2].set_ylabel("Error angular [°]")
    axes[2].set_xlabel("Tiempo desde el inicio del movimiento [s]")
    axes[2].grid(True, alpha=0.3)
    axes[2].legend(fontsize=8, loc="best")
    axes[2].set_title("Error de orientación contra ground truth")
    save_figure(fig, fig_dir, "e4_errores.pdf")


def plot_e4_covariance(run, fig_dir):
    data = run["data"]
    t = data["t"]
    tau = t - t[0]
    cxx, cxy, cyy = data["cov_xx"], data["cov_xy"], data["cov_yy"]
    trace = cxx + cyy
    det = cxx * cyy - cxy * cxy
    disc = np.sqrt(np.maximum(0.0, trace * trace - 4.0 * det))
    major = np.sqrt(np.maximum(0.0, 0.5 * (trace + disc)))
    minor = np.sqrt(np.maximum(0.0, 0.5 * (trace - disc)))
    max_idx = int(np.nanargmax(major))

    fig, (ax_time, ax_xy) = plt.subplots(
        1, 2, figsize=(12, 5), gridspec_kw={"width_ratios": (1.1, 1.0)}
    )
    ax_time.plot(tau, major * 100.0, color="#1f77b4", linewidth=1.2,
                 label="Semieje mayor")
    ax_time.plot(tau, minor * 100.0, color="#d95f02", linewidth=1.2,
                 label="Semieje menor")
    ax_time.axvline(t[max_idx] - t[0], color="0.5", linestyle=":", linewidth=1.0)
    ax_time.set_ylim(0.0, np.nanmax(major) * 100.0 * 1.18)
    ax_time.annotate(
        f"máx.: {major[max_idx] * 100.0:.1f} cm\n"
        f"t = {t[max_idx] - t[0]:.1f} s",
        xy=(t[max_idx] - t[0], major[max_idx] * 100.0),
        xytext=(-105, 22), textcoords="offset points", fontsize=8,
    )
    ax_time.set_xlabel("Tiempo desde el inicio del movimiento [s]")
    ax_time.set_ylabel("Semieje de covarianza [cm]")
    ax_time.grid(True, alpha=0.3)
    ax_time.legend(fontsize=8, loc="best")
    ax_time.set_title("Evolución de la incertidumbre de posición")

    ax_xy.plot(
        IDEAL_SQUARE[:, 0], IDEAL_SQUARE[:, 1],
        color="black", linestyle="--", linewidth=1.3,
        label="Trayectoria deseada",
    )
    ax_xy.plot(data["gt_x"], data["gt_y"], color="0.35", linewidth=1.4,
               label="GT")
    targets = [t[0] + 0.35 * (t[-1] - t[0]), t[max_idx],
               t[0] + 0.62 * (t[-1] - t[0]),
               t[0] + 0.78 * (t[-1] - t[0]), t[-1]]
    cmap = plt.get_cmap("viridis")
    for j, target in enumerate(targets):
        idx = int(np.argmin(np.abs(t - target)))
        cxx_i = cxx[idx]
        cxy_i = cxy[idx]
        cyy_i = cyy[idx]
        vals, vecs = np.linalg.eigh(np.array([[cxx_i, cxy_i], [cxy_i, cyy_i]]))
        order = np.argsort(vals)[::-1]
        vals = vals[order]
        vecs = vecs[:, order]
        major_i = np.sqrt(max(float(vals[0]), 0.0))
        minor_i = np.sqrt(max(float(vals[1]), 0.0))
        angle = np.degrees(np.arctan2(vecs[1, 0], vecs[0, 0]))
        color = cmap(j / max(len(targets) - 1, 1))
        ellipse = plt.matplotlib.patches.Ellipse(
            (data["ekf_x"][idx], data["ekf_y"][idx]),
            2.0 * major_i, 2.0 * minor_i, angle=angle,
            fill=False, edgecolor=color, linewidth=1.6,
        )
        ax_xy.add_patch(ellipse)
        ax_xy.plot(data["ekf_x"][idx], data["ekf_y"][idx], "o",
                   markersize=3.5, color=color)
        ax_xy.annotate(
            f"{t[idx] - t[0]:.0f} s",
            (data["ekf_x"][idx], data["ekf_y"][idx]),
            xytext=(4, 4), textcoords="offset points", fontsize=7,
            color=color,
        )
    ax_xy.set_xlabel("x [m]")
    ax_xy.set_ylabel("y [m]")
    ax_xy.set_aspect("equal", adjustable="box")
    ax_xy.set_xlim(-2.3, 0.55)
    ax_xy.set_ylim(-2.3, 0.35)
    ax_xy.grid(True, alpha=0.3)
    ax_xy.legend(fontsize=8, loc="lower right")
    ax_xy.set_title("Elipses de covarianza de posición")
    save_figure(fig, fig_dir, "e4_covarianza.pdf")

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

    linear_runs = load_e2_runs(data_dir, E2_LINEAR_RUNS)
    angular_runs = load_e2_runs(data_dir, E2_ANGULAR_RUNS)
    if linear_runs or angular_runs:
        all_runs = {
            run["name"]: run for run in linear_runs + angular_runs
        }
        summary["E2"] = {
            "lookahead": 0.1,
            "runs": {
                name: analyze_e2_run(run)
                for name, run in sorted(all_runs.items())
            },
            "linear_sweep": {
                "KTH": 2.5,
                "runs": [run["name"] for run in linear_runs],
            },
            "angular_sweep": {
                "KX": 0.4,
                "KY": 0.4,
                "runs": [run["name"] for run in angular_runs],
            },
        }
        if linear_runs:
            plot_e2_trajectory(linear_runs, fig_dir)
            plot_e2_commands(linear_runs, fig_dir)
        if angular_runs:
            plot_e2_trajectory(
                angular_runs, fig_dir,
                "e2_barrido_angular_trayectorias.pdf",
            )
        generated.append("E2")
    else:
        print("Faltan datos E2 en", data_dir)

    e3_run = load_e3_run(data_dir)
    if e3_run:
        summary["E3"] = analyze_e3_run(e3_run)
        plot_e3_trajectory(e3_run, fig_dir)
        plot_e3_pose_time(e3_run, fig_dir)
        plot_e3_errors(e3_run, fig_dir)
        generated.append("E3")
    else:
        print("Faltan datos E3 en", data_dir)

    e4_run = load_e4_run(data_dir)
    if e4_run:
        summary["E4"] = analyze_e4_run(e4_run, data_dir)
        plot_e4_trajectory(e4_run, fig_dir)
        plot_e4_errors(e4_run, fig_dir)
        plot_e4_covariance(e4_run, fig_dir)
        generated.append("E4")
    else:
        print("Faltan datos E4 en", data_dir)

    (metrics_dir / "metrics.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False)
    )
    print("Generado:", ", ".join(generated) if generated else "sin datos")
    print(f"Métricas: {metrics_dir / 'metrics.json'}")


if __name__ == "__main__":
    main()
