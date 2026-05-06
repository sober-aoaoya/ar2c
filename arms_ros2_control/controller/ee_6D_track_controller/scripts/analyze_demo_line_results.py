#!/usr/bin/env python3
import argparse
import csv
import glob
import os
from datetime import datetime
from typing import Any, Dict, List, Optional, Sequence, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import yaml


def to_float(row: Dict[str, str], key: str, default: float = 0.0) -> float:
    try:
        return float(row.get(key, default))
    except (TypeError, ValueError):
        return default


def mean(values: Sequence[float]) -> float:
    return float(sum(values) / len(values)) if values else 0.0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Analyze demo_line step-response CSVs, plot trajectories, append summary rows."
    )
    parser.add_argument("--config-yaml", default="", help="Path to demo_line.yaml.")
    parser.add_argument("--input-csv", default="", help="Analyze one result CSV. Empty means batch mode.")
    parser.add_argument("--summary-csv", default="", help="Summary CSV output path.")
    parser.add_argument(
        "--projection-plane",
        default="xy",
        choices=["xy", "xz", "yz"],
        help="Projection plane for trajectory plot.",
    )
    return parser.parse_args()


def _resolve_path(base_dir: str, value: str) -> str:
    expanded = os.path.expanduser(value)
    if os.path.isabs(expanded):
        return expanded
    return os.path.normpath(os.path.join(base_dir, expanded))


def _read_yaml_parameters(config_yaml: str) -> Dict[str, Any]:
    with open(config_yaml, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    node_cfg = data.get("demo_line", {})
    params = node_cfg.get("ros__parameters", {})
    return params if isinstance(params, dict) else {}


def _default_config_yaml() -> str:
    script_dir = os.path.dirname(os.path.abspath(__file__))
    pkg_dir = os.path.dirname(script_dir)
    return os.path.join(pkg_dir, "config", "demo_line.yaml")


def _effective_config(args: argparse.Namespace) -> Dict[str, str]:
    config_yaml = os.path.expanduser(args.config_yaml) if args.config_yaml else _default_config_yaml()
    yaml_params: Dict[str, Any] = {}
    yaml_dir = os.getcwd()
    if os.path.exists(config_yaml):
        yaml_params = _read_yaml_parameters(config_yaml)
        yaml_dir = os.path.dirname(config_yaml)

    result_output_dir = str(yaml_params.get("result_output_dir", "")).strip()
    if result_output_dir:
        result_output_dir = _resolve_path(yaml_dir, result_output_dir)

    input_csv = args.input_csv or str(yaml_params.get("result_csv_path", "")).strip()
    if input_csv:
        input_csv = _resolve_path(yaml_dir, input_csv)

    summary_csv = args.summary_csv or str(yaml_params.get("analysis_summary_csv", "")).strip()
    if summary_csv:
        summary_csv = _resolve_path(yaml_dir, summary_csv)
    elif result_output_dir:
        summary_csv = os.path.join(result_output_dir, "demo_line_summary.csv")
    else:
        summary_csv = os.path.join(os.getcwd(), "demo_line_summary.csv")

    return {
        "config_yaml": config_yaml,
        "input_csv": input_csv,
        "result_output_dir": result_output_dir,
        "summary_csv": summary_csv,
        "projection_plane": args.projection_plane,
    }


def _discover_result_csvs(input_csv: str, result_output_dir: str) -> List[str]:
    candidates: List[str] = []
    if input_csv and os.path.exists(input_csv):
        candidates.append(input_csv)
    if result_output_dir:
        files = sorted(glob.glob(os.path.join(result_output_dir, "demo_line_result_*.csv")))
        candidates.extend([f for f in files if not f.endswith("_arrival.csv")])
    return sorted(set(candidates))


def _load_existing_summary_keys(summary_csv: str) -> set:
    if not os.path.exists(summary_csv):
        return set()
    keys = set()
    with open(summary_csv, "r", newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            key = row.get("result_file", "").strip()
            if key:
                keys.add(key)
    return keys


def _split_step_segments(rows: List[Dict[str, str]]) -> List[Tuple[int, int]]:
    if not rows:
        return []
    indices = [0]
    prev = rows[0].get("desired_point", "")
    for i in range(1, len(rows)):
        curr = rows[i].get("desired_point", "")
        if curr != prev:
            indices.append(i)
            prev = curr
    indices.append(len(rows))
    return [(indices[i], indices[i + 1]) for i in range(len(indices) - 1) if indices[i + 1] - indices[i] >= 2]


def _step_metrics(rows: List[Dict[str, str]]) -> Dict[str, float]:
    segments = _split_step_segments(rows)
    settle_list: List[float] = []
    t90_list: List[float] = []
    init_err_list: List[float] = []
    min_err_list: List[float] = []

    for start, end in segments:
        seg = rows[start:end]
        t = [to_float(r, "time_sec") for r in seg]
        e = [to_float(r, "pos_err_m") for r in seg]
        if not e:
            continue
        e0 = max(e[0], 1e-9)
        init_err_list.append(e[0])
        min_err_list.append(min(e))
        t0 = t[0]

        t90 = float("nan")
        for ti, ei in zip(t, e):
            if ei <= 0.1 * e0:
                t90 = ti - t0
                break
        if not math_is_nan(t90):
            t90_list.append(t90)

        settle = float("nan")
        band = 0.02 * e0
        for k in range(len(e)):
            if all(v <= band for v in e[k:]):
                settle = t[k] - t0
                break
        if not math_is_nan(settle):
            settle_list.append(settle)

    return {
        "step_segment_count": float(len(segments)),
        "step_initial_pos_err_m": mean(init_err_list),
        "step_min_pos_err_m": mean(min_err_list),
        "step_t90_s": mean(t90_list),
        "step_settle_2pct_s": mean(settle_list),
    }


def math_is_nan(x: float) -> bool:
    return x != x


def _projection_axes(rows: List[Dict[str, str]], plane: str):
    if plane == "xy":
        tx = [to_float(r, "target_x") for r in rows]
        ty = [to_float(r, "target_y") for r in rows]
        ax = [to_float(r, "actual_x") for r in rows]
        ay = [to_float(r, "actual_y") for r in rows]
        a_pt = (to_float(rows[0], "a_x"), to_float(rows[0], "a_y"))
        b_pt = (to_float(rows[0], "b_x"), to_float(rows[0], "b_y"))
        axis_label = ("X (m)", "Y (m)")
        plane_name = "XY"
    elif plane == "xz":
        tx = [to_float(r, "target_x") for r in rows]
        ty = [to_float(r, "target_z") for r in rows]
        ax = [to_float(r, "actual_x") for r in rows]
        ay = [to_float(r, "actual_z") for r in rows]
        a_pt = (to_float(rows[0], "a_x"), to_float(rows[0], "a_z"))
        b_pt = (to_float(rows[0], "b_x"), to_float(rows[0], "b_z"))
        axis_label = ("X (m)", "Z (m)")
        plane_name = "XZ"
    else:
        tx = [to_float(r, "target_y") for r in rows]
        ty = [to_float(r, "target_z") for r in rows]
        ax = [to_float(r, "actual_y") for r in rows]
        ay = [to_float(r, "actual_z") for r in rows]
        a_pt = (to_float(rows[0], "a_y"), to_float(rows[0], "a_z"))
        b_pt = (to_float(rows[0], "b_y"), to_float(rows[0], "b_z"))
        axis_label = ("Y (m)", "Z (m)")
        plane_name = "YZ"
    return tx, ty, ax, ay, a_pt, b_pt, axis_label, plane_name


def _plot_error_and_projection(rows: List[Dict[str, str]], input_csv: str, plane: str) -> Tuple[str, str]:
    times = [to_float(r, "time_sec") for r in rows]
    pos_err = [to_float(r, "pos_err_m") for r in rows]
    ori_err = [to_float(r, "ori_err_rad") for r in rows]
    t0 = times[0]
    times_rel = [t - t0 for t in times]

    base, _ = os.path.splitext(input_csv)
    err_png = f"{base}_errors.png"
    proj_png = f"{base}_projection_{plane}.png"

    fig, axes = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
    axes[0].plot(times_rel, pos_err, color="tab:blue", linewidth=1.0)
    axes[0].set_ylabel("Position Error (m)")
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(times_rel, ori_err, color="tab:orange", linewidth=1.0)
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("Orientation Error (rad)")
    axes[1].grid(True, alpha=0.3)
    fig.suptitle("demo_line Step-Response Errors")
    fig.tight_layout()
    fig.savefig(err_png, dpi=150)
    plt.close(fig)

    tx, ty, ax, ay, a_pt, b_pt, axis_label, plane_name = _projection_axes(rows, plane)
    pfig, pax = plt.subplots(1, 1, figsize=(8, 7))
    pax.plot(tx, ty, color="tab:blue", linewidth=1.2, label="Target Trajectory")
    pax.plot(ax, ay, color="tab:orange", linewidth=1.0, alpha=0.9, label="Actual Trajectory")
    pax.scatter([a_pt[0]], [a_pt[1]], color="tab:green", s=50, marker="o", label="Target A")
    pax.scatter([b_pt[0]], [b_pt[1]], color="tab:red", s=50, marker="o", label="Target B")
    pax.set_xlabel(axis_label[0])
    pax.set_ylabel(axis_label[1])
    pax.set_title(f"Step Trajectory Projection on {plane_name} Plane")
    pax.grid(True, alpha=0.3)
    pax.axis("equal")
    pax.legend()
    pfig.tight_layout()
    pfig.savefig(proj_png, dpi=150)
    plt.close(pfig)
    return err_png, proj_png


def _append_summary_row(summary_csv: str, summary_row: Dict[str, Any]) -> None:
    summary_dir = os.path.dirname(summary_csv)
    if summary_dir:
        os.makedirs(summary_dir, exist_ok=True)
    file_exists = os.path.exists(summary_csv)
    file_empty = (not file_exists) or os.path.getsize(summary_csv) == 0
    with open(summary_csv, "a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(summary_row.keys()))
        if file_empty:
            writer.writeheader()
        writer.writerow(summary_row)


def _analyze_one_csv(
    input_csv: str,
    summary_csv: str,
    existing_keys: set,
    projection_plane: str,
) -> Optional[Dict[str, Any]]:
    result_file = os.path.basename(input_csv)
    if result_file in existing_keys:
        print(f"[SKIP] Already analyzed: {result_file}")
        return None

    rows: List[Dict[str, str]] = []
    with open(input_csv, "r", newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            rows.append(row)
    if not rows:
        raise RuntimeError(f"Input CSV is empty: {input_csv}")

    run_rows = [r for r in rows if r.get("phase", "") == "RUN_STEP"]
    if not run_rows:
        print(f"[WARN] No RUN_STEP rows in {result_file}, fallback to all rows for analysis.")
        run_rows = rows

    err_png, proj_png = _plot_error_and_projection(run_rows, input_csv, projection_plane)
    step = _step_metrics(run_rows)

    times = [to_float(r, "time_sec") for r in run_rows]
    pos_err = [to_float(r, "pos_err_m") for r in run_rows]
    ori_err = [to_float(r, "ori_err_rad") for r in run_rows]
    t0 = times[0]
    duration = max(0.0, times[-1] - t0)
    meta = run_rows[0]

    summary_row: Dict[str, Any] = {
        "analyzed_time": datetime.now().isoformat(timespec="seconds"),
        "input_csv": input_csv,
        "result_file": result_file,
        "error_plot_png": err_png,
        "projection_plot_png": proj_png,
        "sample_count": len(run_rows),
        "sample_count_total": len(rows),
        "duration_sec": duration,
        "robot_name": meta.get("robot_name", "unknown_robot"),
        "test_cycle_multiple": to_float(meta, "test_cycle_multiple"),
        "cycle_period": to_float(meta, "cycle_period"),
        "a_x": to_float(meta, "a_x"),
        "a_y": to_float(meta, "a_y"),
        "a_z": to_float(meta, "a_z"),
        "a_roll": to_float(meta, "a_roll"),
        "a_pitch": to_float(meta, "a_pitch"),
        "a_yaw": to_float(meta, "a_yaw"),
        "b_x": to_float(meta, "b_x"),
        "b_y": to_float(meta, "b_y"),
        "b_z": to_float(meta, "b_z"),
        "b_roll": to_float(meta, "b_roll"),
        "b_pitch": to_float(meta, "b_pitch"),
        "b_yaw": to_float(meta, "b_yaw"),
        "test_environment": meta.get("test_environment", "unknown"),
        "mean_pos_err_m": mean(pos_err),
        "mean_ori_err_rad": mean(ori_err),
        "max_pos_err_m": max(pos_err) if pos_err else 0.0,
        "max_ori_err_rad": max(ori_err) if ori_err else 0.0,
        **step,
    }
    _append_summary_row(summary_csv, summary_row)
    existing_keys.add(result_file)
    print(f"[OK] Error plot: {err_png}")
    print(f"[OK] Projection plot: {proj_png}")
    print(f"[OK] Summary row appended: {summary_csv}")
    return summary_row


def main() -> None:
    args = parse_args()
    cfg = _effective_config(args)

    csv_files = _discover_result_csvs(
        input_csv=cfg["input_csv"],
        result_output_dir=cfg["result_output_dir"] if cfg["result_output_dir"] else os.path.dirname(cfg["input_csv"]),
    )
    if not csv_files:
        raise FileNotFoundError("No result CSV found for analysis.")

    existing_keys = _load_existing_summary_keys(cfg["summary_csv"])
    new_count = 0
    for csv_file in csv_files:
        row = _analyze_one_csv(
            input_csv=csv_file,
            summary_csv=cfg["summary_csv"],
            existing_keys=existing_keys,
            projection_plane=cfg["projection_plane"],
        )
        if row is not None:
            new_count += 1
    print(
        f"[DONE] analyzed={new_count}, total_found={len(csv_files)}, "
        f"summary={cfg['summary_csv']}"
    )


if __name__ == "__main__":
    main()
