#!/usr/bin/env python3
"""
========================================================================================
TEST CASE B - Figure-8 (Lemniscate) Trajectory Pattern
========================================================================================

PURPOSE:
    This program generates and tests a FIGURE-8 flight path for the drone.
    It's used to validate the trajectory planning system with a complex looping pattern
    that tests smooth transitions and continuous heading changes.

WHAT IT DOES:
    Creates a figure-8 (infinity symbol) trajectory at a fixed altitude, starting from
    the drone's current position. The path uses Lissajous curve mathematics to create
    smooth, continuous curves that test the drone's maneuvering capabilities.

TESTCASE B PARAMETERS:
    - operation_alt_m: Height above ground for the figure-8 flight (meters)
    - top_anchor: GPS coordinates of the top point of the figure-8
                 (this defines the pattern's size and orientation)

MATHEMATICAL BACKGROUND:
    The figure-8 path is generated using parametric equations:
        x(t) = a * sin(t)
        y(t) = b * sin(t) * cos(t)
    This creates a symmetric Lissajous curve (figure-8 shape) that tests:
    - Smooth curvature changes
    - Continuous yaw adjustments
    - Constraint satisfaction through complex geometry

HOW TO USE:
    Option 1 - Generate sample files and run:
        python main_testB.py --generate-sample
    
    Option 2 - Use your own input files:
        python main_testB.py --transmission my_figure8_params.json --telemetry my_drone_status.json
    
    Option 3 - Custom output location:
        python main_testB.py --generate-sample --output-dir /path/to/results

INPUT FILE STRUCTURE:
    transmission JSON (figure-8 parameters):
        {
          "operation_alt_m": 2.5,
          "top_anchor": {"lat": 16.408930, "lon": 120.597950}
        }
    
    telemetry JSON (drone current status):
        {
          "lat": 16.408900,
          "lon": 120.597700,
          "alt": 0.0,
          "yaw_deg": 0.0
        }

OUTPUT FILES:
    - waypoints CSV: Flight path for autopilot (120+ waypoints for smooth curves)
    - metrics CSV: Performance statistics (duration, max speed, max tilt, max yaw rate)
========================================================================================
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Optional, Sequence, Tuple

from mission_testcase_figure8 import run_figure8_mission

# ========== AUTOMATIC PATH DETECTION ==========
# This finds the directory where THIS script is located
# So it works no matter where you clone the repository
SCRIPT_DIR = Path(__file__).resolve().parent
# =============================================


def generate_sample_inputs(output_dir: Path) -> Tuple[Path, Path]:
    """
    Create example input files for testing the figure-8 trajectory.
    
    This function generates two JSON files with realistic sample values:
    1. Transmission file: Contains figure-8 parameters (altitude and top anchor point)
    2. Telemetry file: Contains drone's starting position and heading
    
    The sample creates a figure-8 approximately 8 meters long at 2.5m altitude.
    
    PARAMETERS:
        output_dir: Directory where sample files will be saved
    
    RETURNS:
        Tuple of (transmission_file_path, telemetry_file_path)
    
    GENERATED VALUES:
        - Figure-8 altitude: 2.5 meters above ground
        - Pattern size: ~8 meters long (based on top anchor distance)
        - Starting position: 16.408900°N, 120.597700°E
        - Starting heading: 0° (facing North)
    """
    # Create output directory if it doesn't exist
    output_dir.mkdir(parents=True, exist_ok=True)
    
    # Define figure-8 parameters
    transmission_payload = {
        "operation_alt_m": 2.5,  # Flight altitude in meters
        "top_anchor": {          # Top point of figure-8 (defines size and orientation)
            "lat": 16.408930,    # Latitude in degrees
            "lon": 120.597950     # Longitude in degrees
        },
    }
    
    # Define drone's current status
    telemetry_payload = {
        "lat": 16.408900,    # Current latitude in degrees
        "lon": 120.597700,   # Current longitude in degrees
        "alt": 0.0,          # Current altitude in meters (ground level)
        "yaw_deg": 0.0,      # Current heading in degrees (facing North for figure-8 entry)
    }
    
    # Save files with descriptive names
    transmission_path = output_dir / "transmissionB_sample.json"
    telemetry_path = output_dir / "telemetry_sample.json"
    
    # Write JSON files with readable formatting
    transmission_path.write_text(json.dumps(transmission_payload, indent=2), encoding="utf-8")
    telemetry_path.write_text(json.dumps(telemetry_payload, indent=2), encoding="utf-8")
    
    return transmission_path, telemetry_path


def build_parser() -> argparse.ArgumentParser:
    """
    Set up command-line options for the figure-8 trajectory test.
    
    AVAILABLE OPTIONS:
        --transmission: Path to JSON file with figure-8 parameters
        --telemetry: Path to JSON file with drone status
        --output-dir: Where to save generated waypoints (default: ./test_outputs)
        --generate-sample: Auto-generate example input files for quick testing
    
    RETURNS:
        Configured argument parser for processing user input
    """
    parser = argparse.ArgumentParser(description="Test harness for Testcase B (figure-8).")
    
    # Option 1: Provide your own figure-8 parameters file
    parser.add_argument("--transmission", type=Path, help="Path to Testcase B transmission JSON.")
    
    # Option 2: Provide your own telemetry file
    parser.add_argument("--telemetry", type=Path, help="Path to telemetry snapshot JSON.")
    
    # Option 3: Where to save results
    # Default: test_outputs folder next to this script
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=SCRIPT_DIR / "test_outputs",
        help="Directory for generated CSV outputs (default: ./test_outputs).",
    )
    
    # Option 4: Quick start with sample files
    parser.add_argument(
        "--generate-sample",
        action="store_true",
        help="Generate example transmission/telemetry JSON files inside --output-dir.",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> None:
    """
    Main execution for Testcase B - generates a figure-8 flight pattern.
    
    WORKFLOW:
        1. Parse command-line arguments
        2. Either generate sample files OR use provided input files
        3. Validate that input files exist
        4. Call the figure-8 mission generator
        5. Display output file locations
    
    PARAMETERS:
        argv: Command-line arguments (optional, mainly for testing)
    
    TWO MODES OF OPERATION:
        Mode 1 - Generate samples (--generate-sample):
            Creates example input files and runs the planner with them
        
        Mode 2 - Use existing files:
            Requires both --transmission and --telemetry arguments
            Uses your provided JSON files for planning
    """
    # Step 1: Process command-line options
    parser = build_parser()
    args = parser.parse_args(argv)

    # Step 2: Ensure output directory exists
    output_dir = args.output_dir.resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    # Step 3: Determine which input files to use
    if args.generate_sample:
        # Mode 1: Generate sample input files
        print("[INFO] Generating sample input files...")
        transmission_json, telemetry_json = generate_sample_inputs(output_dir)
        print(f"[INFO] Created: {transmission_json}")
        print(f"[INFO] Created: {telemetry_json}")
    else:
        # Mode 2: Use provided input files
        if not (args.transmission and args.telemetry):
            parser.error("Provide --transmission and --telemetry, or use --generate-sample.")
        
        transmission_json = args.transmission.resolve()
        telemetry_json = args.telemetry.resolve()
        
        # Validate files exist
        if not transmission_json.is_file():
            parser.error(f"Transmission JSON not found: {transmission_json}")
        if not telemetry_json.is_file():
            parser.error(f"Telemetry JSON not found: {telemetry_json}")

    # Step 4: Generate the figure-8 trajectory
    print("[INFO] Running figure-8 trajectory generator...")
    outputs = run_figure8_mission(transmission_json, telemetry_json, output_dir)

    # Step 5: Display results
    print("\n" + "="*70)
    print("[Testcase B] Figure-8 trajectory generation complete!")
    print("="*70)
    print(f"Waypoint CSV: {outputs['waypoints']}")
    print(f"Metrics CSV: {outputs['metrics']}")
    print("\nThese files can be uploaded to the drone's autopilot.")


if __name__ == "__main__":
    main()

