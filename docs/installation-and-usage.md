# Installation & Usage Guide

This guide walks through setting up the simulation stack on Linux, updating the hardcoded local paths, running automated extractions, and customizing mission parameters.

## 1. Prerequisites

### System Packages (Debian / Ubuntu)

Install `xterm`, `mono` (to run Mission Planner on Linux), and basic utilities:

```bash
sudo apt-get update
sudo apt-get install -y xterm mono-complete procps
```

Make sure you are running in a graphical X11 desktop session (so `xterm` and Mission Planner windows can open).

### Python Environment

The codebase was originally written for **Python 2.7** with DroneKit-Python and MAVProxy (see [Troubleshooting](troubleshooting.md#python-3-compatibility) if you plan to adapt it for Python 3).

Install the required Python libraries:

```bash
pip install dronekit dronekit-sitl pymavlink MAVProxy
```

Verify that both CLI tools are available on your `PATH`:

```bash
which dronekit-sitl
which mavproxy.py
```

### Mission Planner

Download the latest Linux-compatible Mission Planner archive from the [ArduPilot Firmware server](https://firmware.ardupilot.org/Tools/MissionPlanner/) and extract it (the default script expects `~/Desktop/MissionPlanner-latest/MissionPlanner.exe`):

```bash
mkdir -p ~/Desktop/MissionPlanner-latest
# Extract MissionPlanner-latest.zip into ~/Desktop/MissionPlanner-latest
```

Test launching it once manually to verify Mono can start the UI:

```bash
mono ~/Desktop/MissionPlanner-latest/MissionPlanner.exe
```

## 2. Configure Local Paths

Before running `extractor.py`, inspect and update the hardcoded paths in two files:

1. **`utils/lunsher.py` (lines 12, 17, 22)**:

   Currently points to `/home/abroot/Desktop/extractData/utils/...`:

   ```python
   proc = subprocess.Popen(['python', '/home/abroot/Desktop/extractData/utils/lunsher_mission_planner.py'])
   proc = subprocess.Popen(['python', '/home/abroot/Desktop/extractData/utils/lunsher_mavproxy.py'])
   proc = subprocess.Popen(['python', '/home/abroot/Desktop/extractData/utils/lunsher_drone_kit_sitl.py', location])
   ```

   Replace `/home/abroot/Desktop/extractData` with the actual path to your cloned repository (or resolve paths relative to `os.path.dirname(__file__)`).

2. **`utils/lunsher_mission_planner.py` (line 4)**:

   Currently points to `~/Desktop/MissionPlanner-latest/MissionPlanner.exe`:

   ```python
   os.system('xterm -e mono ~/Desktop/MissionPlanner-latest/MissionPlanner.exe &')
   ```

   Update this path if you extracted Mission Planner to a different directory.

## 3. Running the Extractor

1. Navigate to the repository root and confirm the `legitimate/` directory exists:

   ```bash
   cd extractor-data-from-missionPlanner
   mkdir -p legitimate
   ```

2. Close any unrelated `xterm` windows you want to keep open (each completed mission terminates all `xterm` PIDs on the host).

3. Start the extraction loop:

   ```bash
   python extractor.py
   ```

4. Monitor progress:
   - Three `xterm` windows open sequentially (DroneKit-SITL, MAVProxy, and Mission Planner).
   - Once armed and in `AUTO` mode, live telemetry tuples (`[alt, pitch, yaw, roll, lon, lat]`) and the active waypoint index print to the terminal once per second.
   - When the mission finishes, the script writes `legitimate/data_trace_<id>.csv`, closes all `xterm` processes, and immediately begins mission `id + 1`.

Press `Ctrl+C` in the main terminal to stop the loop between or during missions (you may need to manually close remaining `xterm` windows if interrupted mid-flight).

## 4. Customizing Simulations

### Geographic Regions & Mission Count (`extractor.py`)

By default, `extractor.py` schedules up to `9,999` missions (`while i < 10000`) across three predefined regions in Algiers, Algeria (each a `0.005° × 0.005°` bounding box, roughly `550 m × 445 m`):

| Region | Mission IDs (`i`) | Start Position (`lat, lon`) | Latitude Bounds (`long_top`–`long_bottom`) | Longitude Bounds (`lat_left`–`lat_right`) |
| --- | --- | --- | --- | --- |
| `region_1` | `1 – 2999` | `36.715947, 3.184400` | `36.7125 – 36.7175` | `3.1815 – 3.1865` |
| `region_2` | `3000 – 5999` | `36.744755, 3.069970` | `36.7415 – 36.7465` | `3.0665 – 3.0715` |
| `region_3` | `6000 – 9999` | `36.774196, 3.056319` | `36.7715 – 36.7765` | `3.0535 – 3.0585` |

> **Note on dictionary key names:** In `extractor.py`, the keys `'long_top'` / `'long_bottom'` store **latitude** values (`~36.7°`), and `'lat_left'` / `'lat_right'` store **longitude** values (`~3.0°–3.1°`). Keep this mapping in mind when editing coordinates.

### Altitude & Waypoint Count (`extractor.py`)

- **Waypoint altitude range**: Controlled by `alt_range` (`'alt_min': 10`, `'alt_max': 15`, in meters).
- **Waypoints per mission**: Controlled by `number_of_points = random.randint(2, 5)`.
- **Starting mission index**: Controlled by `i = 1`. Change this to resume an interrupted run without overwriting existing `data_trace_<id>.csv` files.

### Takeoff Altitude & Telemetry Sampling Rate (`utils/lunsher.py`)

- **Takeoff altitude**: `drone_manager.arm_and_takeoff(10)` (10 meters).
- **Sampling interval**: `time.sleep(1)` inside the `while True:` loop in `lunsh_mission()` (1 Hz). Reduce the sleep duration for higher-frequency traces.
- **Output directory**: Hardcoded as `"legitimate/data_trace_%d.csv" % id`.

### Running Headless Without Mission Planner

DroneKit connects directly to MAVProxy over `udp:127.0.0.1:14552`, so Mission Planner is only needed if you want live GCS visualization. To speed up batch dataset generation by ~35 seconds per mission, you can comment out the `lunsh_mission_planner()` call and `time.sleep(35)` in `extractor.py`.
