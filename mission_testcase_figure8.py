#!/usr/bin/env python3
"""
Mission waypoint generator for the figure-8 testcase (Testcase B).

Inputs:
  --transmission : JSON describing the operational altitude and the GPS coordinate
                   of the top anchor point of the figure-8.
  --telemetry    : JSON snapshot containing the drone's current location/orientation.

Outputs:
  Two CSV files written to ./test_outputs (configurable).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, List, Mapping, Optional, Sequence

import numpy as np

from mission_waypoint_gen import (
    Telemetry,
    enu_to_lla,
    lla_to_enu,
    parse_telemetry,
    rad2deg,
)


@dataclass
class Figure8Transmission:
    operation_alt_m: float
    top_lat: float
    top_lon: float


def read_json(path: Path) -> Mapping[str, object]:
    with path.open("r", encoding="utf-8") as fp:
        return json.load(fp)


def parse_transmission(payload: Mapping[str, object]) -> Figure8Transmission:
    if "transmission" in payload and isinstance(payload["transmission"], Mapping):
        payload = payload["transmission"]  # type: ignore[assignment]

    if "operation_alt_m" not in payload:
        raise ValueError("Transmission missing 'operation_alt_m'.")
    top_anchor = payload.get("top_anchor")
    if not isinstance(top_anchor, Mapping):
        raise ValueError("Transmission missing 'top_anchor' dictionary.")
    if "lat" not in top_anchor or "lon" not in top_anchor:
        raise ValueError("Top anchor must include 'lat' and 'lon'.")

    return Figure8Transmission(
        operation_alt_m=float(payload["operation_alt_m"]),
        top_lat=float(top_anchor["lat"]),
        top_lon=float(top_anchor["lon"]),
    )


def build_figure8_path(
    telemetry: Telemetry,
    transmission: Figure8Transmission,
    samples: int = 120,
) -> np.ndarray:
    origin_lla = np.array([[telemetry.lat, telemetry.lon, telemetry.alt]], dtype=float)
    top_lla = np.array([[transmission.top_lat, transmission.top_lon, telemetry.alt]], dtype=float)
    top_vector = lla_to_enu(top_lla, origin_lla)[0]
    top_xy = top_vector[:2]
    span = float(np.linalg.norm(top_xy))
    if span < 0.5:
        raise ValueError("Top anchor is too close to the current position to define a figure-8.")

    dir_y = top_xy / span
    dir_x = np.array([-dir_y[1], dir_y[0]])

    length_long = max(span * 2.0, 4.0)
    path_width = max(length_long * 0.6, 2.0)
    t = np.linspace(0.0, 2 * math.pi, samples, endpoint=False)
    a = length_long / 4.0
    b = path_width / 4.0
    x_local = a * np.sin(t)
    y_local = b * np.sin(t) * np.cos(t)

    loop_xy = np.outer(y_local, dir_y) + np.outer(x_local, dir_x)
    loop_z = np.full((loop_xy.shape[0],), transmission.operation_alt_m)
    loop_points = np.column_stack((loop_xy, loop_z))

    lead_distance = min(1.5, span * 0.15)
    lead_point = np.array([dir_y[0] * lead_distance, dir_y[1] * lead_distance, transmission.operation_alt_m])

    ascend_point = np.array([0.0, 0.0, transmission.operation_alt_m], dtype=float)
    start_point = np.zeros(3, dtype=float)

    enu_points = [start_point, ascend_point, lead_point]
    enu_points.extend(loop_points)
    enu_points.append(lead_point.copy())
    enu_points.append(ascend_point.copy())
    enu_points.append(start_point.copy())

    return np.array(enu_points), dir_y


def compute_yaw_from_points(enu_points: np.ndarray, preferred_heading: np.ndarray) -> List[float]:
    yaw_list: List[float] = []
    forward_heading = math.atan2(preferred_heading[1], preferred_heading[0])
    for idx in range(len(enu_points)):
        if idx == 0:
            yaw = forward_heading
        elif idx < len(enu_points) - 1:
            delta = enu_points[idx + 1] - enu_points[idx]
            yaw = math.atan2(delta[1], delta[0])
        else:
            delta = enu_points[idx] - enu_points[idx - 1]
            yaw = math.atan2(delta[1], delta[0])
        yaw_list.append(float(yaw))
    return yaw_list


def write_outputs(
    enu_points: np.ndarray,
    yaw_rad: List[float],
    telemetry: Telemetry,
    output_dir: Path,
) -> Dict[str, Path]:
    origin_lla = np.array([[telemetry.lat, telemetry.lon, telemetry.alt]], dtype=float)
    lla_waypoints = enu_to_lla(enu_points, origin_lla)

    heading_deg = np.mod(90.0 - rad2deg(np.unwrap(np.array(yaw_rad, dtype=float))), 360.0)
    speed_profile = []
    for idx in range(len(enu_points)):
        if idx < len(enu_points) - 1:
            dist = float(np.linalg.norm(enu_points[idx + 1] - enu_points[idx]))
        else:
            dist = 0.0
        speed_profile.append(min(4.0, max(0.5, dist)))

    timestamp = datetime.now(timezone.utc)
    stamp = timestamp.strftime("%Y%m%d_%H%M%S")
    waypoints_path = output_dir / f"testcaseB_waypoints_{stamp}.csv"
    metrics_path = output_dir / f"testcaseB_metrics_{stamp}.csv"

    with waypoints_path.open("w", newline="", encoding="utf-8") as fp:
        writer = csv.DictWriter(fp, fieldnames=["seq", "lat", "lon", "alt", "yaw", "speed"])
        writer.writeheader()
        for idx in range(len(enu_points)):
            writer.writerow(
                {
                    "seq": idx,
                    "lat": round(float(lla_waypoints[idx, 0]), 6),
                    "lon": round(float(lla_waypoints[idx, 1]), 6),
                    "alt": round(float(lla_waypoints[idx, 2]), 3),
                    "yaw": round(float(heading_deg[idx]), 2),
                    "speed": round(float(speed_profile[idx]), 3),
                }
            )

    total_distance = float(np.sum(np.linalg.norm(np.diff(enu_points, axis=0), axis=1)))
    estimated_time = total_distance / 3.0 if total_distance > 0 else 0.0
    metrics = {
        "timestamp_utc": timestamp.isoformat(),
        "elapsed_time_s": round(estimated_time, 3),
        "path_length_m": round(total_distance, 3),
        "waypoint_count": len(enu_points),
        "waypoints_file": str(waypoints_path),
        "metrics_file": str(metrics_path),
    }
    with metrics_path.open("w", newline="", encoding="utf-8") as fp:
        writer = csv.DictWriter(fp, fieldnames=list(metrics.keys()))
        writer.writeheader()
        writer.writerow(metrics)

    return {"waypoints": waypoints_path, "metrics": metrics_path}


def run_figure8_mission(transmission_file: Path, telemetry_file: Path, output_dir: Optional[Path]) -> Dict[str, Path]:
    if output_dir is None:
        output_dir = Path(__file__).resolve().parent / "test_outputs"
    output_dir.mkdir(parents=True, exist_ok=True)

    timer_start = time.perf_counter()
    transmission = parse_transmission(read_json(transmission_file))
    telemetry = parse_telemetry(read_json(telemetry_file))
    enu_points, dir_y = build_figure8_path(telemetry, transmission)
    yaw_profile = compute_yaw_from_points(enu_points, dir_y)
    outputs = write_outputs(enu_points, yaw_profile, telemetry, output_dir)
    elapsed = time.perf_counter() - timer_start
    print(f"[Testcase B] Mission generated in {elapsed:.3f}s")
    print(f"Waypoints: {outputs['waypoints']} | Metrics: {outputs['metrics']}")
    return outputs


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Testcase B (figure-8) waypoint generator.")
    parser.add_argument("--transmission", required=True, type=Path, help="Transmission JSON for the maneuver.")
    parser.add_argument("--telemetry", required=True, type=Path, help="Telemetry snapshot JSON.")
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=None,
        help="Directory for generated CSV outputs (default: ./test_outputs).",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    run_figure8_mission(args.transmission, args.telemetry, args.output_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
