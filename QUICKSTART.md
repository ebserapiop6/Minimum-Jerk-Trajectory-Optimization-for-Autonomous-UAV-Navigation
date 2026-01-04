# QUICK START GUIDE
## Minimum-Jerk Trajectory Planning for UAV Navigation

**For Engineers with No Programming Experience**

This guide provides **exact commands** to copy and paste. No coding knowledge required!

---

## Table of Contents

1. [First-Time Setup](#-first-time-setup)
2. [Test Case A: Circular Pattern](#-test-case-a-circular-pattern-python)
3. [Test Case B: Figure-8 Pattern](#-test-case-b-figure-8-pattern-python)
4. [MATLAB Animations](#-matlab-animations)
5. [Real Drone Deployment](#-point-to-point-drone-deployment)
6. [Troubleshooting](#-troubleshooting)

---

## First-Time Setup

### Step 1: Clone the Repository

Open a terminal (Windows PowerShell, Mac Terminal, or Linux Terminal) and run:

```bash
cd Desktop
git clone https://github.com/YOUR_USERNAME/trajectory-planning.git
cd trajectory-planning
```

> **Note**: Replace `YOUR_USERNAME` with the actual GitHub username. After cloning, you'll be inside the `trajectory-planning` folder.

### Step 2: Verify Python Installation

```bash
python --version
```

You should see: `Python 3.10.x` or higher. If not, [download Python here](https://www.python.org/downloads/).

### Step 3: Install Required Python Libraries

**Windows:**
```powershell
pip install numpy scipy
```

**Mac/Linux:**
```bash
pip3 install numpy scipy
```

### Step 4: Verify MATLAB Installation (Optional, for animations)

Open MATLAB and type:
```matlab
ver
```

You should see MATLAB R2020b or later.

---

## Test Case A: Circular Pattern (Python)

This generates a circular flight path at a fixed altitude.

### Quick Test with Sample Data

**Step 1:** Open terminal in the repository folder

**Step 2:** Copy and paste this command:

**Windows:**
```powershell
python main_testA.py --generate-sample
```

**Mac/Linux:**
```bash
python3 main_testA.py --generate-sample
```

### Expected Output

You should see:
```
[INFO] Generating sample input files...
[INFO] Created: test_outputs/transmissionA_sample.json
[INFO] Created: test_outputs/telemetry_sample.json
[INFO] Running circular trajectory generator...
======================================================================
[Testcase A] Circular trajectory generation complete!
======================================================================
Waypoint CSV: test_outputs/mission_waypoints_YYYYMMDD_HHMMSS.csv
Metrics CSV: test_outputs/mission_metrics_YYYYMMDD_HHMMSS.csv

These files can be uploaded to the drone's autopilot.
```

### What Gets Created

- **test_outputs/** folder (appears automatically)
  - `transmissionA_sample.json` - Circle parameters
  - `telemetry_sample.json` - Drone starting position
  - `mission_waypoints_YYYYMMDD_HHMMSS.csv` - Flight path for autopilot (100-150 waypoints)
  - `mission_metrics_YYYYMMDD_HHMMSS.csv` - Performance statistics

### Using Test Input Files

The repository includes pre-configured test files. To use them:

**Windows:**
```powershell
python main_testA.py --transmission test_inputs/target_testcaseA.json --telemetry test_inputs/telemetry.json --output-dir test_outputs
```

**Mac/Linux:**
```bash
python3 main_testA.py --transmission test_inputs/target_testcaseA.json --telemetry test_inputs/telemetry.json --output-dir test_outputs
```

---

## Test Case B: Figure-8 Pattern (Python)

This generates a figure-8 (infinity symbol) flight path.

### Quick Test with Sample Data

**Windows:**
```powershell
python main_testB.py --generate-sample
```

**Mac/Linux:**
```bash
python3 main_testB.py --generate-sample
```

### Expected Output

```
[INFO] Generating sample input files...
[INFO] Created: test_outputs/transmissionB_sample.json
[INFO] Created: test_outputs/telemetry_sample.json
[INFO] Running figure-8 trajectory generator...
======================================================================
[Testcase B] Figure-8 trajectory generation complete!
======================================================================
Waypoint CSV: test_outputs/mission_waypoints_YYYYMMDD_HHMMSS.csv
Metrics CSV: test_outputs/mission_metrics_YYYYMMDD_HHMMSS.csv

These files can be uploaded to the drone's autopilot.
```

### Using Test Input Files

**Windows:**
```powershell
python main_testB.py --transmission test_inputs/target_testcaseB.json --telemetry test_inputs/telemetry.json --output-dir test_outputs
```

**Mac/Linux:**
```bash
python3 main_testB.py --transmission test_inputs/target_testcaseB.json --telemetry test_inputs/telemetry.json --output-dir test_outputs
```

---

## MATLAB Animations

MATLAB provides 3D visualizations and playable animations of the trajectories.

### Test Case A: Circle Animation

**Step 1:** Open MATLAB

**Step 2:** Navigate to the repository folder
```matlab
cd 'C:\Users\YourName\Desktop\trajectory-planning'
```
> **Important**: Replace `YourName` with your Windows username, or use the folder browser in MATLAB (click folder icon in toolbar).

**Step 3:** Copy and paste these commands into MATLAB Command Window:

```matlab
% Load test input files
targetLLA_json = fileread('test_inputs/target_testcaseA.json');
telemetry_struct = jsondecode(fileread('test_inputs/telemetry.json'));

% Generate circular trajectory with animation
[waypoints, metrics] = Benchmark_interp_summarized(targetLLA_json, telemetry_struct);
```

### Test Case B: Figure-8 Animation

**Step 1:** Open MATLAB

**Step 2:** Navigate to the repository folder (same as above)

**Step 3:** Copy and paste:

```matlab
% Load test input files
targetLLA_json = fileread('test_inputs/target_testcaseB.json');
telemetry_struct = jsondecode(fileread('test_inputs/telemetry.json'));

% Generate figure-8 trajectory with animation
[waypoints, metrics] = Benchmark_interp_summarized(targetLLA_json, telemetry_struct);
```

### What You'll See

MATLAB will display:
1. **3D Trajectory Plot** - Blue line showing the complete flight path
2. **Playable Animation Window** - Drone moving along the trajectory with orientation vectors
3. **Kinematic Plots** - 5 panels showing position, velocity, acceleration, jerk, and attitude
4. **Console Output** - Performance metrics and computation time

A video file **Drone_Animation.mp4** will be saved in the folder.

---

## Point to Point Drone Deployment

### Prerequisites

Before flying with the real drone, ensure:
- ✅ Drone telemetry system is active (GPS, IMU, compass)
- ✅ Ground control station (GCS) is connected
- ✅ MAVLink communication established
- ✅ Onboard computer (NVIDIA Jetson) is powered on

---

### Deployment Workflow

```
┌─────────────────────────┐
│  Ground Control Station │
│  (Laptop/Tablet)        │
│  - Sends destination    │
│  - Sends altitude       │
└────────┬────────────────┘
         │ JSON file
         │ (via WiFi/Radio)
         ▼
┌─────────────────────────┐
│  Onboard Computer       │
│  (NVIDIA Jetson)        │
│  - Receives mission     │
│  - Reads drone GPS      │
│  - Generates waypoints  │
└────────┬────────────────┘
         │ CSV waypoints
         │ (via MAVLink)
         ▼
┌─────────────────────────┐
│  Autopilot (PX4/APM)    │
│  - Executes trajectory  │
│  - Controls motors      │
└─────────────────────────┘
```

---

### Step-by-Step Deployment

#### Phase 1: Ground Station Sends Mission

**On Ground Control Station (GCS) Laptop:**

1. Create a file named `groundstation_YYYYMMDD_HHMMSS.json` with this structure:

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

**Replace the coordinates with your actual target:**
- `lat`: Target latitude (degrees)
- `lon`: Target longitude (degrees)
- `alt`: Target altitude above ground (meters)
- `service_ceiling`: Maximum ceiling height (meters)

2. **Transfer this file to the drone's onboard computer** via:
   - WiFi file transfer
   - Radio modem
   - USB stick (if accessible)
   - SCP/SFTP: `scp groundstation_*.json jetson@DRONE_IP:~/trajectory-planning/mission_inputs/`

#### Phase 2: Drone Telemetry Snapshot

**On Drone's Onboard Computer (NVIDIA Jetson):**

The drone continuously broadcasts its GPS position and heading. Create a snapshot file:

**File: `telemetry_YYYYMMDD_HHMMSS.json`**

```json
{
  "lat": 16.408900,
  "lon": 120.597700,
  "alt": 0.0,
  "yaw_deg": 270.0
}
```

**How to get these values:**
- Connect to drone via MAVLink
- Use `mavlink_runner.py` to extract current position:

```bash
python3 mavlink_runner.py --mode telemetry --output mission_inputs/telemetry_$(date +%Y%m%d_%H%M%S).json
```

Or manually query via QGroundControl/Mission Planner and record:
- Current GPS latitude
- Current GPS longitude
- Current altitude (AGL - Above Ground Level)
- Current heading (0=North, 90=East, 180=South, 270=West)

#### Phase 3: Generate Trajectory

**On Drone's Onboard Computer:**

```bash
cd ~/trajectory-planning
python3 main.py
```

**What happens:**
1. Script finds newest `groundstation_*.json` in `mission_inputs/`
2. Script finds newest `telemetry_*.json` in `mission_inputs/`
3. Generates safe flight path (136.4 ms computation time)
4. Saves waypoints to `mission_outputs/mission_waypoints_YYYYMMDD_HHMMSS.csv`

**Expected output:**
```
[INFO] Selected ground-station file: mission_inputs/groundstation_20260104_120000.json
[INFO] Selected telemetry file: mission_inputs/telemetry_20260104_120005.json
Mission run complete.
Generated 107 waypoints.
Waypoint CSV: mission_outputs/mission_waypoints_20260104_120010.csv
Metrics CSV: mission_outputs/mission_metrics_20260104_120010.csv
Max tilt observed: 9.84 deg
```

#### Phase 4: Upload Waypoints to Autopilot

**Option A: Automatic Upload (Recommended)**

```bash
python3 send_destination.py --waypoints mission_outputs/mission_waypoints_LATEST.csv --port /dev/ttyACM0
```

**Option B: Manual Upload via QGroundControl**

1. Connect QGroundControl to drone
2. Go to: **Plan View** → **File** → **Load from file**
3. Select: `mission_outputs/mission_waypoints_YYYYMMDD_HHMMSS.csv`
4. Click: **Upload to Vehicle**

#### Phase 5: Pre-Flight Checks

**Safety Checklist:**
- Waypoint count: 100-150 waypoints (typical)
- Max tilt angle: < 30° (typical: 9-10°)
- Mission duration: Check metrics CSV (typical: 60-70 seconds)
- Obstacle clearance: Verify ceiling gap height
- Battery level: > 50% for test flights
- Manual override ready: Keep RC transmitter in standby

#### Phase 6: Flight Execution

**In QGroundControl/Mission Planner:**

1. **Arm the drone**: Switch to GUIDED mode
2. **Start mission**: Click "Start Mission" button
3. **Monitor progress**: Watch waypoint completion percentage
4. **Emergency stop**: Switch to MANUAL mode if needed

**What to watch:**
- Smooth ascent to operational altitude
- Gradual yaw changes (no sudden rotations)
- Consistent altitude during traversal
- Smooth deceleration before descent
- Safe landing at destination

---

### Understanding the Output Files

#### waypoints CSV Format

```csv
LAT,LON,ALT,HEADING,GROUND_SPEED
16.408900,120.597700,0.00,270.0,0.50
16.408905,120.597700,0.35,268.5,0.85
...
16.408975,120.597865,0.00,45.2,0.30
```

**Columns:**
- `LAT`: Latitude in degrees (WGS84)
- `LON`: Longitude in degrees (WGS84)
- `ALT`: Altitude above ground in meters
- `HEADING`: Heading in degrees (0=North, clockwise)
- `GROUND_SPEED`: Commanded speed in m/s

#### metrics CSV Format

```csv
Parameter,Value,Unit
computation_time_ms,136.4,ms
memory_mb,5.08,MB
waypoint_count,107,waypoints
trajectory_duration_s,69.55,seconds
max_velocity_mps,1.17,m/s
max_acceleration_mps2,3.01,m/s^2
max_jerk_mps3,9.98,m/s^3
max_tilt_deg,9.84,degrees
max_yaw_rate_dps,40.87,deg/s
```

---

### Deployment Example: Complete Session

**Scenario**: Fly from Building A to Building B, clearing a 3.5m ceiling gap.

**Step 1: Prepare on GCS**

```json
// File: groundstation_20260104_140000.json
{
  "targetLLA": {
    "lat": 16.408975,
    "lon": 120.597865,
    "alt": 0.0,
    "service_ceiling": 8.0
  }
}
```

Transfer to drone: `scp groundstation_*.json jetson@192.168.1.100:~/trajectory-planning/mission_inputs/`

**Step 2: On Drone (SSH connection)**

```bash
ssh jetson@192.168.1.100
cd ~/trajectory-planning

# Capture current telemetry
python3 mavlink_runner.py --mode telemetry --output mission_inputs/telemetry_$(date +%Y%m%d_%H%M%S).json

# Generate trajectory
python3 main.py

# Output shows:
# Generated 107 waypoints.
# Max tilt observed: 9.84 deg
# Mission duration: 69.55 s

# Upload to autopilot
python3 send_destination.py --waypoints mission_outputs/mission_waypoints_20260104_140015.csv
```

**Step 3: In QGroundControl**

- Verify waypoint upload: **107 waypoints loaded**
- Check mission overview: **~70 second duration**
- Arm → Start Mission → Monitor execution

**Step 4: Post-Flight Analysis**

```bash
# View performance metrics
cat mission_outputs/mission_metrics_20260104_140015.csv
```

---

## Verification Checklist

Before real flight tests:

- [ ] Test Case A runs successfully with sample data
- [ ] Test Case B runs successfully with sample data
- [ ] MATLAB animations display correctly
- [ ] Output waypoints are in valid GPS coordinates
- [ ] Metrics show constraint satisfaction (all < 100% utilization)
- [ ] Waypoint count is 100-150 (typical range)
- [ ] Mission duration is reasonable (60-90 seconds for short distances)
- [ ] Ground station can communicate with drone
- [ ] Telemetry data is updating in real-time
- [ ] Autopilot accepts waypoint uploads
- [ ] Manual override is tested and functional

---

**Last Updated**: January 4, 2026  
**Version**: 1.0  
**Tested On**: Windows 11, Ubuntu 22.04, macOS Ventura, MATLAB R2023b
