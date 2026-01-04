#!/usr/bin/env python3
"""
Realtime MAVLink bridge for the mission planner.

Listens for destination updates sent over MAVLink, snapshots current telemetry,
and triggers the waypoint planner to emit MAVLink-ready CSV files.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional, Sequence, Tuple

try:
    from pymavlink import mavutil  # type: ignore
except Exception as exc:  # pragma: no cover - environment dependent
    mavutil = None
    MAVLINK_IMPORT_ERROR = exc
else:
    MAVLINK_IMPORT_ERROR = None

from benchmark_interp_summarized import run_mission


@dataclass
class TelemetryState:
    lat: Optional[float] = None
    lon: Optional[float] = None
    alt: Optional[float] = None
    yaw_deg: Optional[float] = None

    def is_complete(self) -> bool:
        return None not in (self.lat, self.lon, self.alt, self.yaw_deg)


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Listen for MAVLink destination updates and run the mission planner."
    )
    parser.add_argument(
        "--connection",
        default="udpin:0.0.0.0:14550",
        help="pymavlink connection string (default: udpin:0.0.0.0:14550).",
    )
    parser.add_argument(
        "--input-dir",
        type=Path,
        default=Path.cwd() / "mission_inputs",
        help="Directory to archive JSON inputs before planning (default: ./mission_inputs).",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=None,
        help="Directory for planner outputs (default: planner module directory).",
    )
    parser.add_argument(
        "--service-ceiling",
        type=float,
        default=8.0,
        help="Fallback service ceiling if destination message omits it (meters).",
    )
    parser.add_argument(
        "--ack-mission",
        action="store_true",
        help="Send MAV_MISSION_ACCEPTED ack after processing a MISSION_ITEM_INT.",
    )
    parser.add_argument(
        "--idle-time",
        type=float,
        default=0.1,
        help="Sleep duration (seconds) when idle waiting for MAVLink messages.",
    )
    return parser.parse_args(argv)


def ensure_mavlink_available() -> None:
    if mavutil is None:
        raise RuntimeError(
            "pymavlink is required for mavlink_runner.py but could not be imported. "
            f"Import error: {MAVLINK_IMPORT_ERROR}"
        )


def wait_for_heartbeat(master: "mavutil.mavlink_connection") -> None:
    print("[INFO] Waiting for MAVLink heartbeat...")
    master.wait_heartbeat()
    print(
        f"[INFO] Connected to system {master.target_system}, component {master.target_component} "
        f"over {master.address}"
    )
    try:
        master.mav.request_data_stream_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_POSITION,
            5,
            1,
        )
        master.mav.request_data_stream_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_EXTRA1,
            10,
            1,
        )
        print("[INFO] Requested GLOBAL_POSITION_INT and ATTITUDE streams.")
    except Exception as exc:
        print(f"[WARN] Failed to request data streams: {exc}")


def to_degrees(angle_rad: float) -> float:
    deg = angle_rad * 180.0 / 3.141592653589793
    return (deg + 360.0) % 360.0


def extract_destination(msg, service_ceiling_default: float) -> Tuple[float, float, float, float]:
    """
    Returns (lat_deg, lon_deg, alt_m, service_ceiling_m).
    """
    if msg.get_type() == "MISSION_ITEM_INT":
        lat = msg.x * 1e-7
        lon = msg.y * 1e-7
        alt = float(msg.z)
        ceiling = getattr(msg, "param1", None) or service_ceiling_default
        return lat, lon, alt, float(ceiling)
    if msg.get_type() == "SET_POSITION_TARGET_GLOBAL_INT":
        lat = msg.lat_int * 1e-7
        lon = msg.lon_int * 1e-7
        alt = float(msg.alt)
        ceiling = service_ceiling_default
        return lat, lon, alt, ceiling
    raise ValueError(f"Unsupported destination message type: {msg.get_type()}")


def snapshot_telemetry(state: TelemetryState) -> dict:
    if not state.is_complete():
        missing = [name for name, value in state.__dict__.items() if value is None]
        raise RuntimeError(f"Telemetry incomplete, missing fields: {missing}")
    return {
        "lat": state.lat,
        "lon": state.lon,
        "alt": state.alt,
        "yaw_deg": state.yaw_deg,
    }


def archive_payloads(
    target_payload: dict,
    telemetry_payload: dict,
    input_dir: Path,
    timestamp: datetime,
) -> Tuple[Path, Path]:
    input_dir.mkdir(parents=True, exist_ok=True)
    stamp = timestamp.strftime("%Y%m%d_%H%M%S")
    target_path = input_dir / f"groundstation_{stamp}.json"
    telemetry_path = input_dir / f"telemetry_{stamp}.json"
    target_path.write_text(json.dumps(target_payload, indent=2), encoding="utf-8")
    telemetry_path.write_text(json.dumps(telemetry_payload, indent=2), encoding="utf-8")
    return target_path, telemetry_path


def mavlink_loop(args: argparse.Namespace) -> None:
    ensure_mavlink_available()
    master = mavutil.mavlink_connection(args.connection)
    wait_for_heartbeat(master)

    telemetry_state = TelemetryState()
    last_destination_stamp = None

    print("[INFO] Listening for destination messages...")

    while True:
        msg = master.recv_match(blocking=False)
        if msg is None:
            time.sleep(args.idle_time)
            continue

        mtype = msg.get_type()

        if mtype == "HEARTBEAT":
            continue
        if mtype == "GLOBAL_POSITION_INT":
            telemetry_state.lat = msg.lat * 1e-7
            telemetry_state.lon = msg.lon * 1e-7
            telemetry_state.alt = msg.relative_alt * 1e-3
        elif mtype == "ATTITUDE":
            telemetry_state.yaw_deg = to_degrees(msg.yaw)
        elif mtype in ("MISSION_ITEM_INT", "SET_POSITION_TARGET_GLOBAL_INT"):
            timestamp = datetime.now(timezone.utc)
            if last_destination_stamp == timestamp:
                continue
            try:
                lat, lon, alt, service_ceiling = extract_destination(msg, args.service_ceiling)
            except Exception as exc:
                print(f"[WARN] Failed to parse destination message ({mtype}): {exc}")
                continue

            if not telemetry_state.is_complete():
                print("[WARN] Destination received but telemetry incomplete; waiting for telemetry updates.")
                continue

            target_payload = {
                "targetLLA": {
                    "lat": lat,
                    "lon": lon,
                    "alt": alt,
                    "service_ceiling": service_ceiling,
                }
            }
            telemetry_payload = snapshot_telemetry(telemetry_state)

            target_path, telemetry_path = archive_payloads(
                target_payload,
                telemetry_payload,
                args.input_dir,
                timestamp,
            )

            print(f"[INFO] Destination received at {timestamp.isoformat()}. Running planner...")
            waypoints, metrics, paths = run_mission(target_path, telemetry_path, args.output_dir)

            print("[INFO] Planner run complete.")
            print(f"  Waypoints CSV: {paths['waypoints']}")
            print(f"  Metrics CSV:   {paths['metrics']}")

            if args.ack_mission and mtype == "MISSION_ITEM_INT":
                master.mav.mission_ack_send(
                    msg.get_srcSystem(),
                    msg.get_srcComponent(),
                    mavutil.mavlink.MAV_MISSION_ACCEPTED,
                )
                print("[INFO] Sent MAV_MISSION_ACCEPTED acknowledgment.")

            last_destination_stamp = timestamp
        else:
            continue


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    try:
        mavlink_loop(args)
    except KeyboardInterrupt:
        print("\n[INFO] MAVLink runner terminated by user.")
        return 0
    except Exception as exc:
        print(f"[ERROR] MAVLink runner failed: {exc}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
