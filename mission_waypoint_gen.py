#!/usr/bin/env python3
"""
Python translation of Benchmark_interp_summarized.m for Jetson deployment.

Reads mission target configuration and telemetry snapshots from JSON files,
computes a minimum-jerk trajectory through a ceiling gap, and emits:
  * A MAVLink-friendly waypoint CSV.
  * A metrics CSV for logging and observability.

Progress is printed to stdout so the operator receives confirmation at each step.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, Iterable, List, Mapping, MutableMapping, Optional, Sequence, Tuple

import numpy as np

try:
    from scipy.interpolate import PchipInterpolator  # type: ignore
except Exception:  # pragma: no cover - optional dependency
    PchipInterpolator = None


# ==================== DRONE PHYSICAL PROPERTIES ====================
# Overall weight (without payload): 2162.7 grams
# Payload weight: 1000 grams
# Total weight: 3162.7 grams (3.1627 kg)
# Dimensions (W x L x H): 65 x 65 x 19.5 cm
#
# NOTE: These constants are defined for documentation and potential future use.
# - Mass properties: Available for thrust/force calculations if needed
# - Dimensions: Used in MATLAB version for 3D visualization; not used in Python
#               waypoint generation (Python focuses on trajectory computation only)
DRONE_MASS_NO_PAYLOAD_KG = 2.1627  # kg
DRONE_PAYLOAD_MASS_KG = 1.0  # kg
DRONE_TOTAL_MASS_KG = DRONE_MASS_NO_PAYLOAD_KG + DRONE_PAYLOAD_MASS_KG  # 3.1627 kg
DRONE_WIDTH_M = 0.65  # m (65 cm)
DRONE_LENGTH_M = 0.65  # m (65 cm)
DRONE_HEIGHT_M = 0.195  # m (19.5 cm)
# ===================================================================


@dataclass
class TargetLLA:
    lat: Optional[float]
    lon: Optional[float]
    alt: Optional[float]
    service_ceiling: float = 8.0


@dataclass
class Telemetry:
    lat: float
    lon: float
    alt: float
    yaw_deg: float


@dataclass
class TiltStats:
    max_tilt: float
    max_index: int
    max_a_h: float
    a_z_at_max: float
    horizontal_acc: np.ndarray
    vertical_acc: np.ndarray
    limit: float
    gravity: float
    angles: np.ndarray


@dataclass
class Trajectory:
    pos: np.ndarray
    vel: np.ndarray
    acc: np.ndarray
    jerk: np.ndarray
    t: np.ndarray
    seg_t: np.ndarray
    t_break: np.ndarray


def read_json_file(path: Path) -> Mapping[str, object]:
    with path.open("r", encoding="utf-8") as fp:
        return json.load(fp)


def parse_target_lla(payload: Mapping[str, object]) -> TargetLLA:
    if "targetLLA" in payload and isinstance(payload["targetLLA"], Mapping):
        payload = payload["targetLLA"]  # type: ignore[assignment]

    lat_val = payload.get("lat")
    lon_val = payload.get("lon")
    alt_val = payload.get("alt")
    required = {"lat": lat_val, "lon": lon_val, "alt": alt_val}
    for key, value in required.items():
        if value is None:
            raise ValueError(f"targetLLA missing required field: {key}")
    service_ceiling = payload.get("service_ceiling", 8.0)

    return TargetLLA(
        lat=float(lat_val) if lat_val is not None else None,
        lon=float(lon_val) if lon_val is not None else None,
        alt=float(alt_val) if alt_val is not None else None,
        service_ceiling=float(service_ceiling),
    )


def parse_telemetry(payload: Mapping[str, object]) -> Telemetry:
    required = ("lat", "lon", "alt", "yaw_deg")
    for key in required:
        if key not in payload:
            raise ValueError(f"Telemetry input missing required field: {key}")
    return Telemetry(
        lat=float(payload["lat"]),
        lon=float(payload["lon"]),
        alt=float(payload["alt"]),
        yaw_deg=float(payload["yaw_deg"]),
    )


def deg2rad(value: float) -> float:
    return value * math.pi / 180.0


def rad2deg(value: float) -> float:
    return value * 180.0 / math.pi


def wrap_to_pi(angle: np.ndarray) -> np.ndarray:
    return (angle + math.pi) % (2 * math.pi) - math.pi


def lla_to_ecef(lat_deg: np.ndarray, lon_deg: np.ndarray, alt: np.ndarray) -> np.ndarray:
    a = 6378137.0
    e2 = 6.69437999014e-3

    lat = np.radians(lat_deg)
    lon = np.radians(lon_deg)

    sin_lat = np.sin(lat)
    cos_lat = np.cos(lat)
    cos_lon = np.cos(lon)
    sin_lon = np.sin(lon)

    N = a / np.sqrt(1 - e2 * sin_lat**2)
    x = (N + alt) * cos_lat * cos_lon
    y = (N + alt) * cos_lat * sin_lon
    z = (N * (1 - e2) + alt) * sin_lat
    return np.column_stack((x, y, z))


def ecef_to_lla(ecef: np.ndarray) -> np.ndarray:
    a = 6378137.0
    e2 = 6.69437999014e-3
    b = a * math.sqrt(1 - e2)
    ep2 = (a**2 - b**2) / b**2

    x = ecef[:, 0]
    y = ecef[:, 1]
    z = ecef[:, 2]

    lon = np.arctan2(y, x)
    p = np.sqrt(x**2 + y**2)
    th = np.arctan2(a * z, b * p)
    sin_th = np.sin(th)
    cos_th = np.cos(th)

    lat = np.arctan2(z + ep2 * b * sin_th**3, p - e2 * a * cos_th**3)
    N = a / np.sqrt(1 - e2 * np.sin(lat) ** 2)
    alt = p / np.cos(lat) - N

    return np.column_stack((np.degrees(lat), np.degrees(lon), alt))


def ecef_to_enu(ecef: np.ndarray, ecef_ref: np.ndarray, lla_ref: np.ndarray) -> np.ndarray:
    lat0 = deg2rad(lla_ref[0, 0])
    lon0 = deg2rad(lla_ref[0, 1])

    sin_lat0 = math.sin(lat0)
    cos_lat0 = math.cos(lat0)
    sin_lon0 = math.sin(lon0)
    cos_lon0 = math.cos(lon0)

    rot = np.array(
        [
            [-sin_lon0, cos_lon0, 0.0],
            [-sin_lat0 * cos_lon0, -sin_lat0 * sin_lon0, cos_lat0],
            [cos_lat0 * cos_lon0, cos_lat0 * sin_lon0, sin_lat0],
        ]
    )

    diff = ecef - ecef_ref
    return diff @ rot.T


def enu_to_ecef(enu: np.ndarray, ecef_ref: np.ndarray, lla_ref: np.ndarray) -> np.ndarray:
    lat0 = deg2rad(lla_ref[0, 0])
    lon0 = deg2rad(lla_ref[0, 1])

    sin_lat0 = math.sin(lat0)
    cos_lat0 = math.cos(lat0)
    sin_lon0 = math.sin(lon0)
    cos_lon0 = math.cos(lon0)

    rot = np.array(
        [
            [-sin_lon0, cos_lon0, 0.0],
            [-sin_lat0 * cos_lon0, -sin_lat0 * sin_lon0, cos_lat0],
            [cos_lat0 * cos_lon0, cos_lat0 * sin_lon0, sin_lat0],
        ]
    )

    ecef = enu @ rot
    return ecef + ecef_ref


def lla_to_enu(lla: np.ndarray, lla_ref: np.ndarray) -> np.ndarray:
    ecef_ref = lla_to_ecef(lla_ref[:, 0], lla_ref[:, 1], lla_ref[:, 2])
    ecef = lla_to_ecef(lla[:, 0], lla[:, 1], lla[:, 2])
    return ecef_to_enu(ecef, ecef_ref, lla_ref)


def enu_to_lla(enu: np.ndarray, lla_ref: np.ndarray) -> np.ndarray:
    ecef_ref = lla_to_ecef(lla_ref[:, 0], lla_ref[:, 1], lla_ref[:, 2])
    ecef = enu_to_ecef(enu, ecef_ref, lla_ref)
    return ecef_to_lla(ecef)


def world_to_grid_idx(point: Sequence[float], xgv: np.ndarray, ygv: np.ndarray, zgv: np.ndarray) -> Tuple[int, int, int]:
    ix = int(np.argmin(np.abs(xgv - point[0])))
    iy = int(np.argmin(np.abs(ygv - point[1])))
    iz = int(np.argmin(np.abs(zgv - point[2])))
    return ix, iy, iz


def compute_tilt_stats(acc: np.ndarray, tilt_limit_rad: float, gravity: float) -> TiltStats:
    if acc.size == 0:
        zeros = np.zeros(1)
        return TiltStats(0.0, 0, 0.0, 0.0, zeros, zeros, tilt_limit_rad, gravity, zeros)

    a_h = np.hypot(acc[:, 0], acc[:, 1])
    a_z = acc[:, 2]
    denom = np.maximum(gravity + a_z, 1e-6)
    angles = np.arctan2(a_h, denom)

    max_index = int(np.argmax(angles))
    max_tilt = float(angles[max_index])

    return TiltStats(
        max_tilt=max_tilt,
        max_index=max_index,
        max_a_h=float(a_h[max_index]),
        a_z_at_max=float(a_z[max_index]),
        horizontal_acc=a_h,
        vertical_acc=a_z,
        limit=tilt_limit_rad,
        gravity=gravity,
        angles=angles,
    )


def interpolate_points(points: np.ndarray, t_way: np.ndarray, t_ctrl: np.ndarray) -> np.ndarray:
    result = np.empty((t_ctrl.size, points.shape[1]), dtype=float)
    for dim in range(points.shape[1]):
        result[:, dim] = np.interp(t_ctrl, t_way, points[:, dim])
    return result


def pchip_interpolate(x: np.ndarray, y: np.ndarray, xs: np.ndarray) -> np.ndarray:
    if PchipInterpolator is not None:
        return PchipInterpolator(x, y, extrapolate=True)(xs)
    return np.interp(xs, x, y)


def build_minimum_jerk_trajectory(
    ctrl_opt: np.ndarray,
    seg_t_guess: Optional[np.ndarray],
    v_max: float,
    transition_idx: Sequence[int],
    samp_pts: int = 500,
) -> Trajectory:
    eps_t = 1e-3
    deltas = np.linalg.norm(np.diff(ctrl_opt, axis=0), axis=1)
    if seg_t_guess is None or seg_t_guess.size == 0:
        seg_t = np.maximum(deltas / v_max, eps_t)
    else:
        seg_t = np.maximum(seg_t_guess, eps_t)

    t_break = np.concatenate(([0.0], np.cumsum(seg_t)))
    total_time = t_break[-1]
    n_ctrl = ctrl_opt.shape[0]
    n_seg = n_ctrl - 1

    vel_ctrl = np.zeros_like(ctrl_opt)
    if n_ctrl >= 2:
        vel_ctrl[0] = (ctrl_opt[1] - ctrl_opt[0]) / max(t_break[1] - t_break[0], eps_t)
        vel_ctrl[-1] = (ctrl_opt[-1] - ctrl_opt[-2]) / max(t_break[-1] - t_break[-2], eps_t)
        for idx in range(1, n_ctrl - 1):
            dt = max(t_break[idx + 1] - t_break[idx - 1], eps_t)
            vel_ctrl[idx] = (ctrl_opt[idx + 1] - ctrl_opt[idx - 1]) / dt

    if len(transition_idx) >= 2:
        start_vec = vel_ctrl[transition_idx[0]]
        end_vec = vel_ctrl[transition_idx[-1]]
        for i, idx in enumerate(transition_idx):
            alpha = i / max(len(transition_idx) - 1, 1)
            vel_ctrl[idx] = (1.0 - alpha) * start_vec + alpha * end_vec

    poly_coeffs = np.zeros((n_seg, 8, 3), dtype=float)
    for seg in range(n_seg):
        T = t_break[seg + 1] - t_break[seg]
        T = max(T, eps_t)

        M = np.array(
            [
                [1, 0, 0, 0, 0, 0, 0, 0],
                [0, 1, 0, 0, 0, 0, 0, 0],
                [0, 0, 2, 0, 0, 0, 0, 0],
                [1, T, T**2, T**3, T**4, T**5, T**6, T**7],
                [0, 1, 2 * T, 3 * T**2, 4 * T**3, 5 * T**4, 6 * T**5, 7 * T**6],
                [0, 0, 2, 6 * T, 12 * T**2, 20 * T**3, 30 * T**4, 42 * T**5],
                [0, 0, 0, 6, 0, 0, 0, 0],
                [0, 0, 0, 6, 24 * T, 60 * T**2, 120 * T**3, 210 * T**4],
            ],
            dtype=float,
        )

        p0 = ctrl_opt[seg]
        pf = ctrl_opt[seg + 1]
        v0 = vel_ctrl[seg]
        vf = vel_ctrl[seg + 1]
        a0 = np.zeros(3, dtype=float)
        af = np.zeros(3, dtype=float)

        for dim in range(3):
            b = np.array([p0[dim], v0[dim], a0[dim], pf[dim], vf[dim], af[dim], 0.0, 0.0], dtype=float)
            coeffs = np.linalg.solve(M, b)
            poly_coeffs[seg, :, dim] = coeffs

    t_dense = np.linspace(0.0, total_time, samp_pts)
    positions = np.zeros((samp_pts, 3), dtype=float)

    for i, t_curr in enumerate(t_dense):
        seg_idx = min(np.searchsorted(t_break, t_curr, side="right") - 1, n_seg - 1)
        seg_idx = max(seg_idx, 0)
        tau = t_curr - t_break[seg_idx]
        tau = np.clip(tau, 0.0, t_break[seg_idx + 1] - t_break[seg_idx])
        for dim in range(3):
            coeffs = poly_coeffs[seg_idx, :, dim]
            positions[i, dim] = np.polyval(coeffs[::-1], tau)

    t = t_dense
    velocities = np.gradient(positions, t, axis=0, edge_order=2)
    accelerations = np.gradient(velocities, t, axis=0, edge_order=2)
    jerks = np.gradient(accelerations, t, axis=0, edge_order=2)

    return Trajectory(
        pos=positions,
        vel=velocities,
        acc=accelerations,
        jerk=jerks,
        t=t,
        seg_t=seg_t,
        t_break=t_break,
    )


def select_waypoint_indices(traj_pos: np.ndarray, yaw_traj: np.ndarray, dist_thresh: float, yaw_thresh: float) -> List[int]:
    keep_idx = [0]
    last_keep = 0
    for idx in range(1, traj_pos.shape[0] - 1):
        delta_pos = traj_pos[idx] - traj_pos[last_keep]
        dist_step = float(np.linalg.norm(delta_pos))
        yaw_delta = float(abs(wrap_to_pi(np.array([yaw_traj[idx] - yaw_traj[last_keep]]))[0]))
        if dist_step >= dist_thresh or yaw_delta >= yaw_thresh:
            keep_idx.append(idx)
            last_keep = idx
    if last_keep != traj_pos.shape[0] - 1:
        keep_idx.append(traj_pos.shape[0] - 1)
    return keep_idx


def get_memory_usage_mb() -> float:
    try:
        import psutil  # type: ignore

        process = psutil.Process()
        return float(process.memory_info().rss) / (1024**2)
    except Exception:
        try:
            import resource  # type: ignore

            usage = resource.getrusage(resource.RUSAGE_SELF)
            rss = getattr(usage, "ru_maxrss", 0.0)
            if sys.platform.startswith("darwin"):
                rss_mb = float(rss) / (1024**2)
            else:
                rss_mb = float(rss) / 1024.0
            return rss_mb
        except Exception:
            return float("nan")


def run_mission(
    target_json: Path,
    telemetry_json: Path,
    output_dir: Optional[Path] = None,
) -> Tuple[List[Dict[str, float]], Dict[str, object], Dict[str, Path]]:
    if output_dir is None:
        output_dir = Path(__file__).resolve().parent / "mission_outputs"
    output_dir = output_dir.resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    timer_start = time.perf_counter()
    mem_before = get_memory_usage_mb()

    target_payload = read_json_file(target_json)
    target = parse_target_lla(target_payload)
    print("[INFO] Ground station signal received.")

    telemetry_payload = read_json_file(telemetry_json)
    telemetry = parse_telemetry(telemetry_payload)
    print("[INFO] Telemetry received.")

    origin_lla = np.array([[telemetry.lat, telemetry.lon, telemetry.alt]], dtype=float)
    target_lat = telemetry.lat if target.lat is None else target.lat
    target_lon = telemetry.lon if target.lon is None else target.lon
    target_alt = telemetry.alt if target.alt is None else target.alt
    target_lla = np.array([[target_lat, target_lon, target_alt]], dtype=float)
    dest_enu = lla_to_enu(target_lla, origin_lla)[0]

    origin = np.zeros(3, dtype=float)
    dest = dest_enu.astype(float)

    initial_yaw = deg2rad(90.0 - telemetry.yaw_deg)

    service_ceiling = float(target.service_ceiling)
    gap_height = 1.0
    wall_offset = 3.0
    wall_halfspan = 1.0
    wall_diag = math.sqrt(2.0) * wall_halfspan
    min_offset = wall_diag + 0.5
    safety_margin = 0.1
    grid_res = 0.25
    clearance_radius = 0.5

    # ==================== PERFORMANCE LIMITS (with 20% safety margin) ====================
    # Specifications: Max speed 26 m/s, Ascent 8 m/s, Descent 10 m/s
    #                 Pitch/Roll 200 deg/s, Yaw 150 deg/s
    # Applied values: 80% of spec for safety margin, rounded to integers
    v_max = 21.0            # m/s (horizontal max speed: 26 * 0.8 = 20.8 → 21)
    v_max_ascent = 6.0      # m/s (max climb rate: 8 * 0.8 = 6.4 → 6)
    v_max_descent = 8.0     # m/s (max descent rate: 10 * 0.8 = 8)
    
    # Derived values (not specified in manual):
    # Max acceleration: Based on thrust-to-weight ratio ~1.5g for 3.16 kg drone
    #                   = 1.5 * 9.81 = 14.7 m/s², with 20% safety = 11.76 → 12 m/s²
    # Max jerk: Based on control response time (~1 sec to max accel)
    #           = 12 m/s² / 1 s = 12 m/s³, with 20% safety = 9.6 → 10 m/s³
    a_max = 12.0            # m/s² (max linear acceleration magnitude)
    j_max = 10.0            # m/s³ (max jerk magnitude)
    
    # Angular velocity limits
    pitch_roll_rate_max = deg2rad(160.0)  # rad/s (200 deg/s * 0.8 = 160 deg/s)
    yaw_rate_max = deg2rad(120.0)         # rad/s (150 deg/s * 0.8 = 120 deg/s)
    # Note: Current trajectory planning uses yaw_rate_max; pitch/roll rates
    #       are implicitly limited by tilt angle constraints
    # =================================================================================
    turn_offset = 0.5
    z_tol = 0.05
    dxy = dest[:2] - origin[:2]
    L = float(np.linalg.norm(dxy))
    dxy_unit = dxy / max(L, 1e-6)

    box_xmin = origin[0] + max(wall_offset, min_offset) * dxy_unit[0] - wall_halfspan
    box_xmax = dest[0] - max(wall_offset, min_offset) * dxy_unit[0] + wall_halfspan
    box_ymin = origin[1] + max(wall_offset, min_offset) * dxy_unit[1] - wall_halfspan
    box_ymax = origin[1] + max(wall_offset, min_offset) * dxy_unit[1] + wall_halfspan
    box_zmax = service_ceiling - gap_height

    walls = [
        {"xmin": box_xmin, "xmax": box_xmax, "ymin": box_ymin, "ymax": box_ymax, "zmax": box_zmax}
    ]

    pad = 2.0
    xmin = min(origin[0], dest[0]) - pad
    xmax = max(origin[0], dest[0]) + pad
    ymin = min(origin[1], dest[1]) - pad
    ymax = max(origin[1], dest[1]) + pad
    floor_level = min(origin[2], dest[2]) - clearance_radius

    xgv = np.arange(xmin, xmax + grid_res * 0.5, grid_res)
    ygv = np.arange(ymin, ymax + grid_res * 0.5, grid_res)
    zgv = np.arange(floor_level, service_ceiling + grid_res * 0.5, grid_res)
    Xg, Yg, Zg = np.meshgrid(xgv, ygv, zgv, indexing="ij")
    occ = np.zeros_like(Xg, dtype=bool)

    mask_box = (
        (Xg >= walls[0]["xmin"] - safety_margin)
        & (Xg <= walls[0]["xmax"] + safety_margin)
        & (Yg >= walls[0]["ymin"] - safety_margin)
        & (Yg <= walls[0]["ymax"] + safety_margin)
        & (Zg >= floor_level)
        & (Zg <= walls[0]["zmax"] + safety_margin)
    )
    occ |= mask_box

    start_idx = world_to_grid_idx(origin, xgv, ygv, zgv)
    goal_idx = world_to_grid_idx(dest, xgv, ygv, zgv)

    occ[:, :, 0] = True
    occ[:, :, -1] = True

    if occ[start_idx]:
        raise RuntimeError("Start is inside an obstacle. Adjust corridor clearance or offsets.")
    if occ[goal_idx]:
        raise RuntimeError("Goal is inside an obstacle. Adjust corridor clearance or offsets.")

    gap_frac = 0.5
    gap_z = walls[0]["zmax"] + gap_frac * (service_ceiling - walls[0]["zmax"] - 0.01)
    gap_center_xy = np.array([(box_xmin + box_xmax) * 0.5, (box_ymin + box_ymax) * 0.5], dtype=float)
    travel_xy = dest[:2] - origin[:2]
    travel_len = float(np.linalg.norm(travel_xy))
    travel_dir = travel_xy / max(travel_len, 1e-6)
    gap_length = max(math.hypot(box_xmax - box_xmin, box_ymax - box_ymin), 1.0)

    gap_entry_xy = gap_center_xy - 0.5 * gap_length * travel_dir
    gap_exit_xy = gap_center_xy + 0.5 * gap_length * travel_dir
    pre_entry_xy = gap_entry_xy - turn_offset * travel_dir
    post_exit_xy = gap_exit_xy + turn_offset * travel_dir

    ascend_z = max(origin[2], gap_z - 0.05)
    descend_z = max(dest[2], gap_z - 0.05)
    rotate_start_z = origin[2] + 0.2 * max(service_ceiling - origin[2], 0.0)
    rotate_start_z = min(rotate_start_z, ascend_z)

    waypoints = [origin.copy()]
    yaw_waypoints = [initial_yaw]
    height_tol = 1e-3
    if rotate_start_z > origin[2] + height_tol and abs(rotate_start_z - ascend_z) > height_tol:
        waypoints.append(np.array([origin[0], origin[1], rotate_start_z], dtype=float))
        yaw_waypoints.append(initial_yaw)

    waypoints.extend(
        [
            np.array([origin[0], origin[1], ascend_z], dtype=float),
            np.array([pre_entry_xy[0], pre_entry_xy[1], gap_z], dtype=float),
            np.array([gap_entry_xy[0], gap_entry_xy[1], gap_z], dtype=float),
            np.array([gap_exit_xy[0], gap_exit_xy[1], gap_z], dtype=float),
            np.array([post_exit_xy[0], post_exit_xy[1], gap_z], dtype=float),
            np.array([dest[0], dest[1], descend_z], dtype=float),
            dest.copy(),
        ]
    )

    travel_yaw = math.atan2(travel_dir[1], travel_dir[0])
    to_dest_vec = dest[:2] - post_exit_xy
    if np.linalg.norm(to_dest_vec) < 1e-6:
        yaw_dest = travel_yaw
    else:
        yaw_dest = math.atan2(to_dest_vec[1], to_dest_vec[0])

    yaw_waypoints.extend(
        [
            travel_yaw,
            travel_yaw,
            travel_yaw,
            travel_yaw,
            yaw_dest,
            yaw_dest,
            yaw_dest,
        ]
    )

    transition_idx = list(range(2, 6))
    cand_idx = np.where(np.abs(np.array(waypoints)[:, 2] - gap_z) < z_tol)[0]
    if cand_idx.size >= 2:
        transition_idx = list(range(int(cand_idx[0]), int(cand_idx[-1]) + 1))

    waypoints_np = np.array(waypoints, dtype=float)
    yaw_waypoints_np = np.unwrap(np.array(yaw_waypoints, dtype=float))

    d_wp = np.linalg.norm(np.diff(waypoints_np, axis=0), axis=1)
    eps_tw = 1e-3
    t_wp = np.concatenate(([0.0], np.cumsum(np.maximum(d_wp / v_max, eps_tw))))
    t_wp_norm = (t_wp - t_wp[0]) / max(t_wp[-1] - t_wp[0], eps_tw)

    print("[INFO] Computing waypoints.")

    transition_idx = list(range(2, 6))
    z_tol = 0.05
    cand_idx = np.where(np.abs(waypoints_np[:, 2] - gap_z) < z_tol)[0]
    if cand_idx.size >= 2:
        transition_idx = list(range(int(cand_idx[0]), int(cand_idx[-1]) + 1))

    transition_points = waypoints_np[transition_idx]
    num_ctrl = 25
    t_way = np.linspace(0.0, 1.0, transition_points.shape[0])
    t_ctrl = np.linspace(0.0, 1.0, num_ctrl)
    ctrl_segment = interpolate_points(transition_points, t_way, t_ctrl)
    ctrl_init = np.vstack([waypoints_np[0], ctrl_segment, waypoints_np[-1]])

    safe_z_local = min(gap_z + 0.05, service_ceiling - 0.01)
    for idx in range(1, ctrl_init.shape[0] - 1):
        x, y, z = ctrl_init[idx]
        inside_box = box_xmin <= x <= box_xmax and box_ymin <= y <= box_ymax
        if inside_box:
            ctrl_init[idx, 2] = max(z, safe_z_local)
        dist_to_gap = np.linalg.norm(ctrl_init[idx, :2] - gap_center_xy)
        if dist_to_gap <= (gap_length * 0.75):
            ctrl_init[idx, 2] = max(ctrl_init[idx, 2], gap_z)

    corridor_offset = 3.0
    corridor_halfspan = wall_halfspan

    walls.append(
        {
            "xmin": origin[0] - corridor_offset * dxy_unit[0] - corridor_halfspan,
            "xmax": origin[0] - corridor_offset * dxy_unit[0] + corridor_halfspan,
            "ymin": origin[1] - corridor_offset * dxy_unit[1] - corridor_halfspan,
            "ymax": origin[1] - corridor_offset * dxy_unit[1] + corridor_halfspan,
            "zmax": service_ceiling,
        }
    )
    walls.append(
        {
            "xmin": dest[0] + corridor_offset * dxy_unit[0] - corridor_halfspan,
            "xmax": dest[0] + corridor_offset * dxy_unit[0] + corridor_halfspan,
            "ymin": dest[1] + corridor_offset * dxy_unit[1] - corridor_halfspan,
            "ymax": dest[1] + corridor_offset * dxy_unit[1] + corridor_halfspan,
            "zmax": service_ceiling,
        }
    )

    for wall in walls[-2:]:
        mask = (
            (Xg >= wall["xmin"] - safety_margin)
            & (Xg <= wall["xmax"] + safety_margin)
            & (Yg >= wall["ymin"] - safety_margin)
            & (Yg <= wall["ymax"] + safety_margin)
            & (Zg >= floor_level)
            & (Zg <= wall["zmax"])
        )
        occ |= mask

    n_ctrl = ctrl_init.shape[0]
    locked_idx = [1, n_ctrl - 2]
    free_idx = [idx for idx in range(1, n_ctrl - 1) if idx not in locked_idx]
    safe_z_constraint = walls[0]["zmax"] + 0.1

    ctrl_opt = ctrl_init.copy()
    for idx in free_idx:
        ctrl_opt[idx, 2] = max(ctrl_opt[idx, 2], safe_z_constraint)
    safe_z_global = max(wall["zmax"] for wall in walls) + 0.1
    for idx in locked_idx:
        ctrl_opt[idx, 2] = max(ctrl_opt[idx, 2], safe_z_global)

    transition_ctrl_idx = np.where(np.abs(ctrl_opt[:, 2] - gap_z) < z_tol)[0]
    if transition_ctrl_idx.size < 2:
        transition_ctrl_idx = np.arange(1, ctrl_opt.shape[0] - 1)

    samp_pts = 500
    theta_max_deg = 30.0
    tilt_limit_rad = deg2rad(theta_max_deg)
    tilt_tol_rad = deg2rad(0.5)
    gravity = 9.81
    max_tilt_iters = 12
    seg_t = None
    scale_safety = 1.02
    vel_tol = 1e-3
    acc_tol = 1e-3
    jerk_tol = 1e-3
    yaw_rate_tol = deg2rad(0.5)

    tilt_stats = compute_tilt_stats(np.zeros((0, 3)), tilt_limit_rad, gravity)
    max_speed_obs = 0.0
    max_acc_obs = 0.0
    max_jerk_obs = 0.0
    max_yaw_rate_obs = 0.0
    yaw_traj = np.zeros(1)
    traj = None

    for _ in range(max_tilt_iters):
        traj = build_minimum_jerk_trajectory(ctrl_opt, seg_t, v_max, transition_ctrl_idx, samp_pts)
        tilt_stats = compute_tilt_stats(traj.acc, tilt_limit_rad, gravity)

        speed_profile = np.linalg.norm(traj.vel, axis=1)
        acc_profile = np.linalg.norm(traj.acc, axis=1)
        jerk_profile = np.linalg.norm(traj.jerk, axis=1)

        max_speed_obs = float(np.max(speed_profile))
        max_acc_obs = float(np.max(acc_profile))
        max_jerk_obs = float(np.max(jerk_profile))

        t_norm = (traj.t - traj.t[0]) / max(traj.t[-1] - traj.t[0], eps_tw)
        yaw_traj = np.unwrap(pchip_interpolate(t_wp_norm, yaw_waypoints_np, t_norm))
        yaw_rate_profile = np.abs(np.gradient(yaw_traj, traj.t))
        max_yaw_rate_obs = float(np.max(yaw_rate_profile))

        scale_candidates = [1.0]

        if tilt_stats.max_tilt > tilt_limit_rad + tilt_tol_rad:
            tan_limit = math.tan(tilt_limit_rad)
            numerator = tilt_stats.max_a_h - tan_limit * tilt_stats.a_z_at_max
            scale_sq = numerator / (gravity * tan_limit)
            if not math.isfinite(scale_sq) or scale_sq <= 1.0:
                scale_sq = math.tan(tilt_stats.max_tilt) / tan_limit
            scale_candidates.append(math.sqrt(max(scale_sq, scale_safety)))

        if max_speed_obs > v_max + vel_tol:
            scale_candidates.append(max_speed_obs / v_max + (scale_safety - 1.0))
        if max_acc_obs > a_max + acc_tol:
            scale_candidates.append(math.sqrt(max_acc_obs / a_max) + (scale_safety - 1.0))
        if max_jerk_obs > j_max + jerk_tol:
            scale_candidates.append((max_jerk_obs / j_max) ** (1.0 / 3.0) + (scale_safety - 1.0))
        if max_yaw_rate_obs > yaw_rate_max + yaw_rate_tol:
            scale_candidates.append(max_yaw_rate_obs / yaw_rate_max + (scale_safety - 1.0))

        overall_scale = max(scale_candidates)
        if overall_scale <= 1.0 + 1e-3:
            break
        seg_t = traj.seg_t * overall_scale

    if traj is None:
        raise RuntimeError("Trajectory generation failed.")

    if tilt_stats.max_tilt > tilt_limit_rad + tilt_tol_rad:
        print(
            f"[WARN] Maximum tilt {rad2deg(tilt_stats.max_tilt):.2f} deg exceeds "
            f"{theta_max_deg:.2f} deg limit even after scaling."
        )
    else:
        print(
            f"[INFO] Max tilt {rad2deg(tilt_stats.max_tilt):.2f} deg "
            f"within {theta_max_deg:.2f} deg limit."
        )

    for observed, limit, label in [
        (max_speed_obs, v_max, "Velocity"),
        (max_acc_obs, a_max, "Acceleration"),
        (max_jerk_obs, j_max, "Jerk"),
        (rad2deg(max_yaw_rate_obs), rad2deg(yaw_rate_max), "Yaw rate"),
    ]:
        if observed > limit + 1e-3:
            print(f"[WARN] {label} limit exceeded: {observed:.2f} > {limit:.2f}")

    dist_thresh = 1.5
    yaw_thresh = deg2rad(1.0)
    keep_idx = select_waypoint_indices(traj.pos, yaw_traj, dist_thresh, yaw_thresh)

    heading_deg_full = np.mod(90.0 - np.degrees(yaw_traj), 360.0)
    enu_waypoints = traj.pos[keep_idx]
    heading_selected = heading_deg_full[keep_idx]
    speed_selected = np.minimum(np.linalg.norm(traj.vel[keep_idx], axis=1), v_max)

    lla_waypoints = enu_to_lla(enu_waypoints, origin_lla)
    lat_deg = np.round(lla_waypoints[:, 0], 6)
    lon_deg = np.round(lla_waypoints[:, 1], 6)
    seq = np.arange(lla_waypoints.shape[0])

    mission_waypoints: List[Dict[str, float]] = []
    for idx, (lat, lon, alt, yaw_deg, speed) in enumerate(
        zip(lat_deg, lon_deg, lla_waypoints[:, 2], heading_selected, speed_selected)
    ):
        mission_waypoints.append(
            {
                "seq": int(idx),
                "lat": float(lat),
                "lon": float(lon),
                "alt": float(round(alt, 3)),
                "yaw": float(round(yaw_deg, 2)),
                "speed": float(round(speed, 3)),
            }
        )

    print("[INFO] Waypoints generated.")

    elapsed_time = time.perf_counter() - timer_start
    mem_after = get_memory_usage_mb()
    mem_used = mem_after - mem_before if math.isfinite(mem_after) and math.isfinite(mem_before) else float("nan")

    timestamp_utc = datetime.now(timezone.utc)
    timestamp_str = timestamp_utc.strftime("%Y%m%d_%H%M%S")
    waypoints_filename = f"mission_waypoints_{timestamp_str}.csv"
    metrics_filename = f"mission_metrics_{timestamp_str}.csv"
    waypoints_path = output_dir / waypoints_filename
    metrics_path = output_dir / metrics_filename

    with waypoints_path.open("w", newline="", encoding="utf-8") as fp:
        writer = csv.DictWriter(fp, fieldnames=["seq", "lat", "lon", "alt", "yaw", "speed"])
        writer.writeheader()
        writer.writerows(mission_waypoints)

    metrics_row = {
        "timestamp_utc": timestamp_utc.isoformat(),
        "elapsed_time_s": round(elapsed_time, 4),
        "memory_used_mb": round(mem_used, 4) if math.isfinite(mem_used) else "",
        "max_tilt_deg": round(rad2deg(tilt_stats.max_tilt), 4),
        "max_speed_mps": round(max_speed_obs, 4),
        "max_acc_mps2": round(max_acc_obs, 4),
        "max_jerk_mps3": round(max_jerk_obs, 4),
        "max_yaw_rate_degps": round(rad2deg(max_yaw_rate_obs), 4),
        "trajectory_time_s": round(float(traj.t[-1]), 4),
        "waypoint_count": len(mission_waypoints),
        "metrics_file": str(metrics_path),
        "waypoints_file": str(waypoints_path),
    }

    with metrics_path.open("w", newline="", encoding="utf-8") as fp:
        writer = csv.DictWriter(
            fp,
            fieldnames=[
                "timestamp_utc",
                "elapsed_time_s",
                "memory_used_mb",
                "max_tilt_deg",
                "max_speed_mps",
                "max_acc_mps2",
                "max_jerk_mps3",
                "max_yaw_rate_degps",
                "trajectory_time_s",
                "waypoint_count",
                "metrics_file",
                "waypoints_file",
            ],
        )
        writer.writeheader()
        writer.writerow(metrics_row)

    mission_metrics: Dict[str, object] = metrics_row.copy()
    mission_metrics["timestamp_utc"] = timestamp_utc
    mission_metrics["metrics_file"] = metrics_path
    mission_metrics["waypoints_file"] = waypoints_path

    print("[INFO] Log generated.")
    print("\n--- Performance Summary ---")
    print(f"Elapsed time: {elapsed_time:.4f} seconds")
    if math.isfinite(mem_used):
        print(f"Memory used: {mem_used:.2f} MB")
    print(f"Max tilt observed: {rad2deg(tilt_stats.max_tilt):.2f} deg (limit {theta_max_deg:.2f} deg)")
    print(f"Max speed observed: {max_speed_obs:.2f} m/s (limit {v_max:.2f} m/s)")
    print(f"Max accel observed: {max_acc_obs:.2f} m/s^2 (limit {a_max:.2f} m/s^2)")
    print(f"Max jerk observed: {max_jerk_obs:.2f} m/s^3 (limit {j_max:.2f} m/s^3)")
    print(
        f"Max yaw rate observed: {rad2deg(max_yaw_rate_obs):.2f} deg/s "
        f"(limit {rad2deg(yaw_rate_max):.2f} deg/s)"
    )
    print(f"Total trajectory time: {traj.t[-1]:.2f} s")
    print(f"Waypoint count: {len(mission_waypoints)}")
    print(f"Metrics saved to: {metrics_path}")
    print(f"Waypoints saved to: {waypoints_path}")
    print("--- End of Measurement ---\n")

    return mission_waypoints, mission_metrics, {"waypoints": waypoints_path, "metrics": metrics_path}


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Mission waypoint generator for ceiling gap navigation.")
    parser.add_argument("--target", required=True, type=Path, help="Path to JSON describing the destination break-in.")
    parser.add_argument("--telemetry", required=True, type=Path, help="Path to JSON telemetry snapshot.")
    parser.add_argument(
        "--output-dir",
        default=None,
        type=Path,
        help="Directory to receive output CSV files (defaults to this script's directory).",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    mission_waypoints, mission_metrics, paths = run_mission(args.target, args.telemetry, args.output_dir)

    print(f"Generated {len(mission_waypoints)} mission waypoints.")
    print(f"Waypoint CSV: {paths['waypoints']}")
    print(f"Metrics CSV: {paths['metrics']}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
