#!/usr/bin/env python3
"""
Utility for the ground-station laptop to send a destination waypoint to the Jetson via MAVLink.
"""
from __future__ import annotations

import argparse
from pathlib import Path

try:
    from pymavlink import mavutil  # type: ignore
except ImportError as exc:  # pragma: no cover - environment dependent
    raise SystemExit(
        "pymavlink is required on the ground-station laptop. "
        "Install with: pip install pymavlink"
    ) from exc


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Send a destination waypoint to the Jetson over MAVLink.")
    parser.add_argument(
        "--connection",
        default="udpout:192.168.1.50:14550",
        help="pymavlink connection string to the Jetson (default: udpout:192.168.1.50:14550).",
    )
    parser.add_argument("--lat", type=float, required=True, help="Destination latitude in degrees.")
    parser.add_argument("--lon", type=float, required=True, help="Destination longitude in degrees.")
    parser.add_argument("--alt", type=float, required=True, help="Destination altitude (meters, relative).")
    parser.add_argument(
        "--service-ceiling",
        type=float,
        default=8.0,
        help="Service ceiling sent in param1 (optional, meters).",
    )
    parser.add_argument(
        "--frame",
        default="GLOBAL_RELATIVE_ALT",
        choices=["GLOBAL", "GLOBAL_RELATIVE_ALT"],
        help="MAV_FRAME used in the mission item (default: GLOBAL_RELATIVE_ALT).",
    )
    parser.add_argument(
        "--component-id",
        type=int,
        default=1,
        help="Component ID of the sending station (default: 1).",
    )
    return parser


def main() -> None:
    parser = build_parser()
    args = parser.parse_args()

    frame_map = {
        "GLOBAL": mavutil.mavlink.MAV_FRAME_GLOBAL,
        "GLOBAL_RELATIVE_ALT": mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
    }
    frame = frame_map[args.frame]

    print(f"[INFO] Connecting to autopilot via {args.connection}...")
    master = mavutil.mavlink_connection(args.connection, source_system=255, source_component=args.component_id)
    master.wait_heartbeat()
    print(
        f"[INFO] Heartbeat received from system {master.target_system}, component {master.target_component}."
    )

    lat_int = int(args.lat * 1e7)
    lon_int = int(args.lon * 1e7)

    print("[INFO] Sending destination using MISSION_ITEM_INT...")
    master.mav.mission_item_int_send(
        master.target_system,
        master.target_component,
        0,  # seq
        frame,
        mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
        0,  # current
        1,  # autocontinue
        args.service_ceiling,  # param1
        0,
        0,
        0,
        lat_int,
        lon_int,
        args.alt,
    )
    print("[INFO] Destination sent.")


if __name__ == "__main__":
    main()
