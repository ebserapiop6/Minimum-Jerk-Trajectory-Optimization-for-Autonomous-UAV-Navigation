# Mission Outputs Folder

This folder will automatically be created when you run the trajectory planner.

## Generated Files

### Waypoint Files
- **mission_waypoints_YYYYMMDD_HHMMSS.csv** - MAVLink-compatible flight path
  - Contains: LAT, LON, ALT, HEADING, GROUND_SPEED
  - Typically 100-150 waypoints
  - Ready for autopilot upload

### Metrics Files
- **mission_metrics_YYYYMMDD_HHMMSS.csv** - Performance statistics
  - Computation time and memory usage
  - Maximum observed kinematic values
  - Constraint utilization percentages
  - Mission duration estimate

## Usage

These CSV files can be:
1. Uploaded to PX4/ArduPilot autopilot via QGroundControl
2. Transferred via MAVLink using `send_destination.py`
3. Analyzed for performance validation
4. Archived for flight records

## Notes

- Files are timestamped for easy identification
- Old files are preserved (not overwritten)
- Waypoint files are typically 5-10 KB
- Metrics files are typically 1-2 KB
