#!/usr/bin/env python3
"""
Mission waypoint generator for the circular testcase (Testcase A).

Inputs:
  --transmission : JSON describing the desired maneuver (operational altitude and
                   the GPS coordinates of the point opposite the drone on the circle).
  --telemetry    : JSON snapshot containing the drone's current location/orientation.

Outputs:
  Two CSV files written to the specified output directory (defaults to ./test_outputs):
    * mission_waypoints_YYYYMMDD_HHMMSS.csv
    * mission_metrics_YYYYMMDD_HHMMSS.csv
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
class CircleTransmission:
    operation_alt_m: float
    opposite_lat: float
    opposite_lon: float


def read_json(path: Path) -> Mapping[str, object]:
    with path.open("r", encoding="utf-8") as fp:
        return json.load(fp)


def parse_transmission(payload: Mapping[str, object]) -> CircleTransmission:
    if "transmission" in payload and isinstance(payload["transmission"], Mapping):
        payload = payload["transmission"]  # type: ignore[assignment]

    if "operation_alt_m" not in payload:
        raise ValueError("Transmission missing 'operation_alt_m'.")
    op_alt = float(payload["operation_alt_m"])

    opposite = payload.get("opposite_point")
    if not isinstance(opposite, Mapping):
        raise ValueError("Transmission missing 'opposite_point' dictionary.")
    if "lat" not in opposite or "lon" not in opposite:
        raise ValueError("Opposite point must include 'lat' and 'lon'.")

    return CircleTransmission(
        operation_alt_m=op_alt,
        opposite_lat=float(opposite["lat"]),
        opposite_lon=float(opposite["lon"]),
    )


def build_circle_path(
    telemetry: Telemetry,
    transmission: CircleTransmission,
    samples: int = 72,
) -> np.ndarray:
    origin_lla = np.array([[telemetry.lat, telemetry.lon, telemetry.alt]], dtype=float)
    opposite_lla = np.array([[transmission.opposite_lat, transmission.opposite_lon, telemetry.alt]], dtype=float)
    opp_vector = lla_to_enu(opposite_lla, origin_lla)[0]
    opp_xy = opp_vector[:2]
    radius = float(np.linalg.norm(opp_xy) / 2.0)
    if radius < 0.25:
        raise ValueError("Opposite point distance too small to define a circle.")

    center_xy = opp_xy * 0.5
    start_vector = -center_xy
    start_angle = math.atan2(start_vector[1], start_vector[0])
    angles = start_angle + np.linspace(0.0, 2 * math.pi, samples, endpoint=False)

    circle_xy = np.column_stack(
        (center_xy[0] + radius * np.cos(angles), center_xy[1] + radius * np.sin(angles))
    )
    circle_z = np.full((circle_xy.shape[0],), transmission.operation_alt_m)
    circle_points = np.column_stack((circle_xy, circle_z))

    ascend_point = np.array([0.0, 0.0, transmission.operation_alt_m], dtype=float)
    start_point = np.zeros(3, dtype=float)

    enu_points = [start_point, ascend_point]
    enu_points.extend(circle_points)
    enu_points.append(ascend_point.copy())
    enu_points.append(start_point.copy())

    return np.array(enu_points)


def compute_yaw_from_points(enu_points: np.ndarray) -> List[float]:
    yaw_list: List[float] = []
    for idx in range(len(enu_points)):
        if idx < len(enu_points) - 1:
            delta = enu_points[idx + 1] - enu_points[idx]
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
    waypoints_path = output_dir / f"testcaseA_waypoints_{stamp}.csv"
    metrics_path = output_dir / f"testcaseA_metrics_{stamp}.csv"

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


def run_circle_mission(transmission_file: Path, telemetry_file: Path, output_dir: Optional[Path]) -> Dict[str, Path]:
    if output_dir is None:
        output_dir = Path(__file__).resolve().parent / "test_outputs"
    output_dir.mkdir(parents=True, exist_ok=True)

    timer_start = time.perf_counter()
    transmission = parse_transmission(read_json(transmission_file))
    telemetry = parse_telemetry(read_json(telemetry_file))
    enu_points = build_circle_path(telemetry, transmission)
    outputs = write_outputs(enu_points, compute_yaw_from_points(enu_points), telemetry, output_dir)
    elapsed = time.perf_counter() - timer_start
    print(f"[Testcase A] Mission generated in {elapsed:.3f}s")
    print(f"Waypoints: {outputs['waypoints']} | Metrics: {outputs['metrics']}")
    return outputs


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Testcase A (circular) waypoint generator.")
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
    run_circle_mission(args.transmission, args.telemetry, args.output_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
