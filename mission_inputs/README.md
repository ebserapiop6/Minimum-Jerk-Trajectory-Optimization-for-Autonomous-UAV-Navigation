# Mission Inputs Folder

This folder should contain JSON files from the ground control station and telemetry system.

## Required Files

### For Point-to-Point Missions (main.py)

1. **groundstation_YYYYMMDD_HHMMSS.json** - Target destination and ceiling
2. **telemetry_YYYYMMDD_HHMMSS.json** - Current drone position and heading

## File Format Examples

### groundstation_YYYYMMDD_HHMMSS.json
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

### telemetry_YYYYMMDD_HHMMSS.json
```json
{
  "lat": 16.408900,
  "lon": 120.597700,
  "alt": 0.0,
  "yaw_deg": 270.0
}
```

## Notes

- Files are automatically detected by timestamp
- The script always uses the NEWEST file with each prefix
- You can have multiple files - only the latest is used
