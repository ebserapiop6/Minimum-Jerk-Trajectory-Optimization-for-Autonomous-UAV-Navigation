#!/usr/bin/env python3
"""
========================================================================================
EXAMPLE: Real Drone Deployment
========================================================================================

This example shows how to use the trajectory planner with REAL drone telemetry
and ground station commands for actual flight operations.

PREREQUISITES:
    - Drone is powered on and connected
    - MAVLink communication established
    - GPS lock achieved (HDOP < 2.0)
    - Ground control station active

WORKFLOW:
    1. Receive mission target from ground control station
    2. Query current drone position and heading
    3. Generate trajectory
    4. Upload waypoints to autopilot
    5. Monitor execution

HOW TO USE:
    python deployment_example.py --mode simulation  # Test without real drone
    python deployment_example.py --mode live --port /dev/ttyACM0  # Real drone
========================================================================================
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Dict, Any

# ========== AUTOMATIC PATH DETECTION ==========
SCRIPT_DIR = Path(__file__).resolve().parent
# =============================================


def create_sample_mission_files(output_dir: Path) -> Dict[str, Path]:
    """
    Create sample groundstation and telemetry files for testing.
    
    In real deployment, these would come from:
    - Ground Control Station (GCS) via radio/WiFi
    - Drone's MAVLink telemetry stream
    
    RETURNS:
        Dictionary with paths to created files
    """
    output_dir.mkdir(parents=True, exist_ok=True)
    
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    
    # Sample mission from ground station
    groundstation_data = {
        "targetLLA": {
            "lat": 16.408975,  # Target latitude (degrees)
            "lon": 120.597865,  # Target longitude (degrees)
            "alt": 0.0,         # Target altitude above ground (meters)
            "service_ceiling": 8.0  # Maximum ceiling height (meters)
        }
    }
    
    # Sample telemetry from drone
    telemetry_data = {
        "lat": 16.408900,   # Current latitude (from GPS)
        "lon": 120.597700,  # Current longitude (from GPS)
        "alt": 0.0,         # Current altitude AGL (from barometer)
        "yaw_deg": 270.0    # Current heading (from compass, 0=North)
    }
    
    groundstation_path = output_dir / f"groundstation_{timestamp}.json"
    telemetry_path = output_dir / f"telemetry_{timestamp}.json"
    
    groundstation_path.write_text(json.dumps(groundstation_data, indent=2))
    telemetry_path.write_text(json.dumps(telemetry_data, indent=2))
    
    return {
        "groundstation": groundstation_path,
        "telemetry": telemetry_path
    }


def simulate_drone_telemetry(port: str = None) -> Dict[str, Any]:
    """
    Simulate querying real drone telemetry via MAVLink.
    
    In real deployment, this would:
    1. Connect to autopilot via serial port
    2. Request GLOBAL_POSITION_INT message
    3. Request ATTITUDE message
    4. Parse and return current state
    
    PARAMETERS:
        port: Serial port for MAVLink (e.g., /dev/ttyACM0, COM3)
    
    RETURNS:
        Dictionary with current drone state
    """
    print("[SIMULATION] Querying drone telemetry...")
    print(f"[SIMULATION] Port: {port if port else 'Not specified'}")
    
    # In real deployment, replace this with actual MAVLink queries
    # Example using pymavlink:
    #   from pymavlink import mavutil
    #   master = mavutil.mavlink_connection(port)
    #   msg = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
    #   telemetry = {
    #       "lat": msg.lat / 1e7,
    #       "lon": msg.lon / 1e7,
    #       "alt": msg.relative_alt / 1000.0,
    #       "yaw_deg": msg.hdg / 100.0
    #   }
    
    telemetry = {
        "lat": 16.408900,
        "lon": 120.597700,
        "alt": 0.0,
        "yaw_deg": 270.0
    }
    
    print(f"[SIMULATION] Current position: {telemetry['lat']:.6f}, {telemetry['lon']:.6f}")
    print(f"[SIMULATION] Current altitude: {telemetry['alt']:.2f} m")
    print(f"[SIMULATION] Current heading: {telemetry['yaw_deg']:.1f}°")
    
    return telemetry


def receive_ground_station_command(port: str = None) -> Dict[str, Any]:
    """
    Simulate receiving mission target from ground control station.
    
    In real deployment, this would:
    1. Listen on radio/WiFi for incoming JSON messages
    2. Validate message format and coordinates
    3. Acknowledge receipt to GCS
    
    PARAMETERS:
        port: Communication port (radio modem, WiFi, etc.)
    
    RETURNS:
        Dictionary with mission target
    """
    print("[SIMULATION] Waiting for ground station command...")
    print(f"[SIMULATION] Listening on: {port if port else 'WiFi'}")
    
    # In real deployment, this would receive data from GCS
    # Example:
    #   msg = radio_receive()
    #   target = json.loads(msg)
    #   radio_send_ack()
    
    target = {
        "targetLLA": {
            "lat": 16.408975,
            "lon": 120.597865,
            "alt": 0.0,
            "service_ceiling": 8.0
        }
    }
    
    print(f"[SIMULATION] Received target: {target['targetLLA']['lat']:.6f}, {target['targetLLA']['lon']:.6f}")
    print(f"[SIMULATION] Service ceiling: {target['targetLLA']['service_ceiling']:.1f} m")
    
    return target


def main():
    """
    Main deployment workflow.
    """
    parser = argparse.ArgumentParser(
        description="Example deployment workflow for real drone operations"
    )
    parser.add_argument(
        "--mode",
        choices=["simulation", "live"],
        default="simulation",
        help="Simulation mode (no real hardware) or live mode (real drone)"
    )
    parser.add_argument(
        "--port",
        default=None,
        help="Serial port for MAVLink connection (e.g., /dev/ttyACM0, COM3)"
    )
    
    args = parser.parse_args()
    
    print("\n" + "="*70)
    print("DEPLOYMENT EXAMPLE - Trajectory Planning System")
    print("="*70)
    print(f"Mode: {args.mode.upper()}")
    print("="*70 + "\n")
    
    # Step 1: Receive mission from ground control station
    print("[STEP 1] Receiving mission target from ground control station...")
    groundstation_data = receive_ground_station_command(args.port)
    
    # Step 2: Query current drone telemetry
    print("\n[STEP 2] Querying current drone position and heading...")
    telemetry_data = simulate_drone_telemetry(args.port)
    
    # Step 3: Save to files (for main.py to read)
    print("\n[STEP 3] Saving mission inputs...")
    mission_inputs_dir = SCRIPT_DIR / "mission_inputs"
    mission_inputs_dir.mkdir(exist_ok=True)
    
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    
    groundstation_path = mission_inputs_dir / f"groundstation_{timestamp}.json"
    telemetry_path = mission_inputs_dir / f"telemetry_{timestamp}.json"
    
    groundstation_path.write_text(json.dumps(groundstation_data, indent=2))
    telemetry_path.write_text(json.dumps(telemetry_data, indent=2))
    
    print(f"    Saved: {groundstation_path}")
    print(f"    Saved: {telemetry_path}")
    
    # Step 4: Call trajectory planner
    print("\n[STEP 4] Generating trajectory...")
    print("    Command: python main.py")
    print("    (In real deployment, this would execute automatically)")
    
    if args.mode == "simulation":
        print("\n[SIMULATION MODE] Trajectory generation would produce:")
        print("    - mission_outputs/mission_waypoints_YYYYMMDD_HHMMSS.csv")
        print("    - mission_outputs/mission_metrics_YYYYMMDD_HHMMSS.csv")
        print("\n[SIMULATION MODE] To actually generate, run:")
        print(f"    python main.py")
    
    # Step 5: Upload to autopilot (simulated)
    print("\n[STEP 5] Uploading waypoints to autopilot...")
    if args.mode == "live":
        print("    Command: python send_destination.py --waypoints mission_outputs/mission_waypoints_LATEST.csv")
        print(f"    Port: {args.port}")
    else:
        print("    [SIMULATION] Waypoint upload would transfer ~107 waypoints to autopilot")
        print("    [SIMULATION] MAVLink mission protocol would be used")
    
    # Step 6: Pre-flight checks
    print("\n[STEP 6] Pre-flight verification checklist:")
    checklist = [
        "GPS lock achieved (HDOP < 2.0)",
        "Battery level > 50%",
        "Waypoint count: 100-150 (typical)",
        "Max tilt angle < 30° (typical: 9-10°)",
        "Mission duration < 90 seconds",
        "Obstacle clearance verified",
        "Manual override ready"
    ]
    for item in checklist:
        print(f"    ☐ {item}")
    
    print("\n" + "="*70)
    print("DEPLOYMENT WORKFLOW COMPLETE")
    print("="*70)
    print("\nNext steps for LIVE flight:")
    print("  1. Review generated waypoints in QGroundControl")
    print("  2. Verify trajectory on map overlay")
    print("  3. Confirm all checklist items")
    print("  4. Arm drone and start mission")
    print("  5. Monitor execution in real-time")
    print("\n")


if __name__ == "__main__":
    main()
