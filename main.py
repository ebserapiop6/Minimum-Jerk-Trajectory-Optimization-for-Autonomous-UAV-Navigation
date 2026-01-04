#!/usr/bin/env python3
"""
========================================================================================
MAIN ENTRY POINT - Point-to-Point Trajectory Planning
========================================================================================

PURPOSE:
    This is the main program for embedded deployment on the drone's onboard computer
    (NVIDIA Jetson). It automatically finds the latest mission instructions and current
    drone status, then generates a safe flight path.

WHAT IT DOES:
    1. Looks in a folder for the newest mission target file (where to fly)
    2. Looks for the newest telemetry file (where drone is now)
    3. Calls the trajectory planner to create a safe path
    4. Saves the waypoints as a CSV file for the autopilot

HOW TO USE:
    Basic usage (uses default folders):
        python main.py
    
    Custom input folder:
        python main.py --input-dir /path/to/mission_files
    
    Custom output folder:
        python main.py --output-dir /path/to/save_waypoints

INPUT FILES EXPECTED:
    - groundstation_YYYYMMDD_HHMMSS.json  (mission target coordinates)
    - telemetry_YYYYMMDD_HHMMSS.json     (current drone position and heading)

OUTPUT FILES GENERATED:
    - mission_waypoints_YYYYMMDD_HHMMSS.csv  (flight path for autopilot)
    - mission_metrics_YYYYMMDD_HHMMSS.csv    (flight statistics for analysis)
========================================================================================
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Optional, Sequence

from mission_waypoint_gen import run_mission

# ========== AUTOMATIC PATH DETECTION ==========
# This finds the directory where THIS script is located
# So it works no matter where you clone the repository
SCRIPT_DIR = Path(__file__).resolve().parent
# =============================================


def find_latest_json(directory: Path, prefix: str) -> Path:
    """
    Find the most recently created JSON file with the given prefix.
    
    This function searches a directory for JSON files that start with a specific
    prefix (like "groundstation_" or "telemetry_") and returns the newest one
    based on file modification time.
    
    PARAMETERS:
        directory: The folder to search in (e.g., "mission_inputs")
        prefix: The start of the filename to look for (e.g., "groundstation_")
    
    RETURNS:
        The full path to the newest matching file
    
    EXAMPLE:
        If directory contains:
            - groundstation_20260101_120000.json (older)
            - groundstation_20260104_153000.json (newer)
        This function returns the path to the second file.
    """
    # Create search pattern (e.g., "groundstation_*.json")
    pattern = f"{prefix}*.json"
    
    # Find all matching files and sort by modification time (newest first)
    candidates = sorted(
        directory.glob(pattern),
        key=lambda path: path.stat().st_mtime,
        reverse=True,
    )
    
    # Check if any files were found
    if not candidates:
        raise FileNotFoundError(f"No JSON files matching '{pattern}' found in {directory}")
    
    # Return the newest file
    return candidates[0]


def build_parser() -> argparse.ArgumentParser:
    """
    Set up the command-line options for this program.
    
    This creates the interface that lets users specify folders and file prefixes
    when running the program from the terminal.
    
    AVAILABLE OPTIONS:
        --input-dir: Where to find mission and telemetry files (default: ./mission_inputs)
        --output-dir: Where to save generated waypoints (default: planner decides)
        --ground-prefix: Start of groundstation filenames (default: groundstation_)
        --telemetry-prefix: Start of telemetry filenames (default: telemetry_)
    
    RETURNS:
        A configured argument parser ready to process command-line arguments
    """
    parser = argparse.ArgumentParser(
        description="Scan an input directory for the latest ground-station and telemetry JSON snapshots and run the mission planner."
    )
    
    # Option 1: Where to find input files
    # Default: mission_inputs folder next to this script
    parser.add_argument(
        "--input-dir",
        type=Path,
        default=SCRIPT_DIR / "mission_inputs",
        help="Directory containing ground-station and telemetry JSON files (default: ./mission_inputs).",
    )
    
    # Option 2: Where to save output files
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=None,
        help="Directory for generated CSV outputs (default: planner module directory).",
    )
    
    # Option 3: Prefix for groundstation files
    parser.add_argument(
        "--ground-prefix",
        default="groundstation_",
        help="Filename prefix for ground-station JSON files (default: groundstation_).",
    )
    
    # Option 4: Prefix for telemetry files
    parser.add_argument(
        "--telemetry-prefix",
        default="telemetry_",
        help="Filename prefix for telemetry JSON files (default: telemetry_).",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    """
    Main program execution - coordinates all steps of the trajectory planning process.
    
    WORKFLOW:
        Step 1: Parse command-line arguments to get folder locations
        Step 2: Verify input directory exists
        Step 3: Find newest groundstation file (target location)
        Step 4: Find newest telemetry file (current drone status)
        Step 5: Call trajectory planner to generate safe flight path
        Step 6: Display results summary to user
    
    PARAMETERS:
        argv: Command-line arguments (optional, mainly used for testing)
    
    RETURNS:
        0 if successful, non-zero if error occurred
    
    ERROR HANDLING:
        - Exits with error message if input directory doesn't exist
        - Exits with error message if no groundstation files found
        - Exits with error message if no telemetry files found
    """
    # Step 1: Set up command-line options
    parser = build_parser()
    args = parser.parse_args(argv)

    # Step 2: Verify the input directory exists
    input_dir = args.input_dir.resolve()
    if not input_dir.is_dir():
        parser.error(f"Input directory does not exist: {input_dir}")

    # Step 3: Find the most recent groundstation file (mission target)
    try:
        ground_json = find_latest_json(input_dir, args.ground_prefix)
    except FileNotFoundError as exc:
        parser.error(str(exc))
    
    # Step 4: Find the most recent telemetry file (drone position/heading)
    try:
        telemetry_json = find_latest_json(input_dir, args.telemetry_prefix)
    except FileNotFoundError as exc:
        parser.error(str(exc))

    # Display which files were selected
    print(f"[INFO] Selected ground-station file: {ground_json}")
    print(f"[INFO] Selected telemetry file: {telemetry_json}")

    # Step 5: Run the trajectory planner
    # This generates waypoints for the autopilot and computes flight metrics
    waypoints, metrics, paths = run_mission(ground_json, telemetry_json, args.output_dir)

    # Step 6: Display results summary
    print("Mission run complete.")
    print(f"Generated {len(waypoints)} waypoints.")
    print(f"Waypoint CSV: {paths['waypoints']}")
    print(f"Metrics CSV: {paths['metrics']}")
    print(f"Max tilt observed: {metrics['max_tilt_deg']} deg")

    return 0


if __name__ == "__main__":
    # This runs when you execute: python main.py
    sys.exit(main())
