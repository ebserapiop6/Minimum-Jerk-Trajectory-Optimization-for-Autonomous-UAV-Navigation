# Minimum-Jerk Trajectory Planning for UAV Navigation

This repository contains the implementation of a computationally efficient trajectory planning system for autonomous UAV navigation through constrained indoor environments with ceiling gap obstacles.

## Repository Contents

### Main Programs (Entry Points)

| File | Purpose | Usage |
|------|---------|-------|
| `main.py` | **Point-to-Point Mission Planning** | Default production mode for embedded deployment |
| `main_testA.py` | **Testcase A: Circular Pattern** | Generate circular flight trajectory for testing |
| `main_testB.py` | **Testcase B: Figure-8 Pattern** | Generate figure-8 (Lissajous) trajectory for testing |

### Core Library Files

| File | Purpose |
|------|---------|
| `mission_waypoint_gen.py` | Core trajectory planning engine (Python translation of MATLAB) |
| `mission_testcase_circle.py` | Circular trajectory generator for Testcase A |
| `mission_testcase_figure8.py` | Figure-8 trajectory generator for Testcase B |
| `mavlink_runner.py` | MAVLink protocol interface for autopilot communication |
| `send_destination.py` | Utility for transmitting waypoints to drone |

### MATLAB Implementation

| File | Purpose |
|------|---------|
| `Benchmark_interp_summarized.m` | Original MATLAB implementation with animation support |

### Test Input Files

The `test_inputs/` directory contains sample JSON files:
- `target_testcaseA.json` - Parameters for circular trajectory
- `target_testcaseB.json` - Parameters for figure-8 trajectory
- `telemetry.json` - Sample drone status (position and heading)

## Quick Start Guide

### Running Point-to-Point Missions

```bash
# Use default folders (./mission_inputs for input, auto-generate output path)
python main.py

# Specify custom folders
python main.py --input-dir /path/to/inputs --output-dir /path/to/outputs
```

### Running Test Case A (Circle)

```bash
# Quick test with auto-generated sample files
python main_testA.py --generate-sample

# Use custom input files
python main_testA.py --transmission my_circle.json --telemetry my_telemetry.json

# Using test_inputs folder
python main_testA.py --transmission test_inputs/target_testcaseA.json --telemetry test_inputs/telemetry.json
```

### Running Test Case B (Figure-8)

```bash
# Quick test with auto-generated sample files
python main_testB.py --generate-sample

# Use custom input files
python main_testB.py --transmission my_figure8.json --telemetry my_telemetry.json

# Using test_inputs folder
python main_testB.py --transmission test_inputs/target_testcaseB.json --telemetry test_inputs/telemetry.json
```

### Running MATLAB Animation

```matlab
% In MATLAB command window:
cd 'path/to/GitHub/folder'

% For Testcase A (circle):
targetLLA_json = fileread('test_inputs/target_testcaseA.json');
telemetry_struct = jsondecode(fileread('test_inputs/telemetry.json'));
[waypoints, metrics] = Benchmark_interp_summarized(targetLLA_json, telemetry_struct);

% For Testcase B (figure-8):
targetLLA_json = fileread('test_inputs/target_testcaseB.json');
telemetry_struct = jsondecode(fileread('test_inputs/telemetry.json'));
[waypoints, metrics] = Benchmark_interp_summarized(targetLLA_json, telemetry_struct);
```

## Input File Formats

### Point-to-Point Mission (main.py)

**groundstation_YYYYMMDD_HHMMSS.json:**
```json
{
  "targetLLA": {
    "lat": 16.408975,
    "lon": 120.597865,
    "alt": 0.0,
    "service_ceiling": 8.0
  }
}
```

**telemetry_YYYYMMDD_HHMMSS.json:**
```json
{
  "lat": 16.408900,
  "lon": 120.597700,
  "alt": 0.0,
  "yaw_deg": 270.0
}
```

### Testcase A - Circle (main_testA.py)

**Transmission file:**
```json
{
  "operation_alt_m": 3.0,
  "opposite_point": {
    "lat": 16.408950,
    "lon": 120.597900
  }
}
```

### Testcase B - Figure-8 (main_testB.py)

**Transmission file:**
```json
{
  "operation_alt_m": 3.5,
  "top_anchor": {
    "lat": 16.408930,
    "lon": 120.597950
  }
}
```

## Output Files

All programs generate two CSV files:

1. **mission_waypoints_YYYYMMDD_HHMMSS.csv** - MAVLink-compatible waypoint sequence
   - Columns: LAT, LON, ALT, HEADING, GROUND_SPEED
   - Ready for upload to PX4/ArduPilot autopilots
   - Typically 100-150 waypoints after decimation

2. **mission_metrics_YYYYMMDD_HHMMSS.csv** - Performance statistics
   - Computation time, memory usage
   - Maximum observed: velocity, acceleration, jerk, tilt angle, yaw rate
   - Mission duration, waypoint count
   - Constraint utilization percentages

## Algorithm Overview

The trajectory planner implements a **minimum-jerk optimization** approach with the following key features:

### Core Algorithm Pipeline

1. **Coordinate Transformation** (LLA → ECEF → ENU)
   - Converts GPS coordinates to local Cartesian frame
   - Enables metric-based trajectory planning

2. **Strategic Waypoint Planning**
   - Five-phase decomposition: ascent, approach, traversal, clearance, descent
   - Enforces vertical-then-horizontal motion separation

3. **Control Point Refinement** (PCHIP Interpolation)
   - Estimates velocities at waypoints
   - Preserves monotonicity and smoothness

4. **Trajectory Generation** (7th-Degree Polynomials)
   - Piecewise polynomial segments with C³ continuity
   - Ensures smooth jerk profiles (no motor current spikes)

5. **Iterative Constraint Satisfaction**
   - Decoupled time-scaling approach
   - Enforces kinematic limits: velocity, acceleration, jerk, tilt, yaw rate
   - Typically converges in 3-5 iterations (136.4 ms execution time)

6. **Waypoint Decimation** (MAVLink Interface)
   - Reduces 500-point dense trajectory to ~107 waypoints
   - 78.6% data reduction while maintaining tracking accuracy
   - Distance-based and curvature-based thresholding

### Key Performance Characteristics

| Metric | Value | Specification |
|--------|-------|---------------|
| Computation Time | 136.4 ms | < 2000 ms target |
| Memory Footprint | 5.08 MB | < 100 MB available |
| Generated Waypoints | 107 | 100-200 MAVLink limit |
| Constraint Convergence | 5 iterations | < 12 maximum |

### Constraint Specifications (DJI Inspire 3 with 20% Safety Margins)

| Parameter | Safety Limit | Typical Observed |
|-----------|--------------|------------------|
| Linear Velocity | 21.00 m/s | 1.17 m/s (5.6% utilization) |
| Acceleration | 12.00 m/s² | 3.01 m/s² (25.1% utilization) |
| **Jerk** | **10.00 m/s³** | **9.98 m/s³ (99.8% utilization)** |
| Tilt Angle | 30.00° | 9.84° (32.8% utilization) |
| Yaw Rate | 120.00°/s | 40.87°/s (34.1% utilization) |

**Note:** Jerk constraint dominance extends mission duration to ensure cargo stability and smooth motor commands, at the cost of underutilizing velocity and acceleration capabilities.

## Testing & Validation

### Testcase A: Circular Trajectory
- **Pattern**: Circular loop at constant altitude
- **Purpose**: Validate basic constraint satisfaction with continuous curvature
- **Default Samples**: 72 waypoints around circumference
- **Key Tests**: Yaw continuity, velocity smoothness, altitude holding

### Testcase B: Figure-8 (Lemniscate) Trajectory
- **Pattern**: Infinity symbol using Lissajous curve mathematics
  - Parametric equations: `x(t) = a·sin(t)`, `y(t) = b·sin(t)·cos(t)`
- **Purpose**: Validate complex maneuvering with simultaneous XY motion
- **Default Samples**: 120 waypoints for smooth curves
- **Key Tests**: High-curvature transitions, continuous yaw changes, jerk limits

## Dependencies

### Python Requirements
- Python 3.10+
- NumPy (numerical computing)
- SciPy (PCHIP interpolation)

### MATLAB Requirements
- MATLAB R2020b or later
- No additional toolboxes required

## System Architecture

```
┌─────────────────────────────────────────────────────────────┐
│  Ground Control Station (GCS)                               │
│  - Sends mission target (JSON)                              │
└────────────────┬────────────────────────────────────────────┘
                 │
                 ▼
┌─────────────────────────────────────────────────────────────┐
│  Onboard Computer (NVIDIA Jetson Xavier NX)                │
│  ┌───────────────────────────────────────────────────────┐ │
│  │  main.py / main_testA.py / main_testB.py             │ │
│  └─────────────────────┬─────────────────────────────────┘ │
│                        │                                     │
│  ┌─────────────────────▼─────────────────────────────────┐ │
│  │  mission_waypoint_gen.py                              │ │
│  │  - Coordinate transformations (LLA/ECEF/ENU)          │ │
│  │  - Strategic waypoint planning                        │ │
│  │  - 7th-degree polynomial trajectory generation        │ │
│  │  - Iterative constraint satisfaction                  │ │
│  │  - Waypoint decimation                                │ │
│  └─────────────────────┬─────────────────────────────────┘ │
│                        │                                     │
│  ┌─────────────────────▼─────────────────────────────────┐ │
│  │  Output: mission_waypoints_*.csv                      │ │
│  └─────────────────────┬─────────────────────────────────┘ │
└────────────────────────┼─────────────────────────────────────┘
                         │
                         ▼
┌─────────────────────────────────────────────────────────────┐
│  Flight Controller (PX4 / ArduPilot)                        │
│  - Receives waypoints via MAVLink                           │
│  - Executes trajectory tracking control                     │
└─────────────────────────────────────────────────────────────┘
```

## Citation

If you use this code in your research, please cite:

```bibtex
@mastersthesis{trajectory_planning_2026,
  author = {[Ethan Serapio]},
  title = {Minimum-Jerk Trajectory Optimization for Autonomous UAV Navigation Through Constrained Indoor Environments},
  school = {University of the Philippines},
  year = {2026},
  type = {ME 298 Course Requirement},
  note = {ME 298 Project}
}
```

## License

All Rights Reserved by the Author for the program script and manuscript

## Author

- **Primary Author**: [Ethan Serapio]
- **Institution**: University of the Philippines - National Graduate School of Engineering

## Known Limitations

1. **Jerk Constraint Dominance**: Current uniform 10 m/s³ jerk limit causes severe underutilization of velocity (5.6%) and acceleration (25.1%) capabilities, extending mission duration 3-5× beyond platform capabilities.

2. **High-Frequency Oscillations**: Waypoint decimation (500→107 points) introduces observable kinematic oscillations, particularly in acceleration and jerk profiles during traverse phases. Trade-off accepted for embedded memory compatibility.

3. **Vertical Transition Overshoot**: PCHIP velocity estimation causes 0.62m (17.7%) altitude overshoot during vertical-to-horizontal transitions due to mathematical requirements of C³ continuity.

4. **Phase-Invariant Constraints**: Identical constraint limits applied across all mission phases (ascent, traverse, descent), ignoring contextual risk factors. Ground proximity phases could benefit from tightened limits.

## Future Enhancements

- **Phase-Adaptive Jerk Constraints**: Altitude-dependent, curvature-sensitive limits
- **Velocity-Jerk Coupled Optimization**: Replace decoupled scaling with Pareto frontier exploration
- **Adaptive Waypoint Decimation**: Curvature-based density adjustment
- **Vertical Transition Refinement**: Eliminate PCHIP-imposed momentum artifacts
- **Energy-Optimal Time Allocation**: Battery discharge model integration
- **Real-Time Replanning**: Dynamic obstacle avoidance via onboard perception

---

**For questions or issues, please contact: Ethan Serapio | ebserapio.p6@gmail.com | ebserapio1@up.edu.ph**
