# Architecture & Module Reference

This document describes how `extractor-data-from-missionPlanner` orchestrates simulated ArduCopter flights and documents every module and function in the repository.

## Simulation Lifecycle

For each mission ID `i` (from `1` to `9999`), `extractor.py` generates a randomized waypoint list `pos_list` inside the active geographic region and calls `mission(i, pos_list)`:

```mermaid
sequenceDiagram
    participant Ext as extractor.py
    participant SITL as DroneKit-SITL (xterm)
    participant MPX as MAVProxy (xterm)
    participant MP as Mission Planner (xterm)
    participant DK as utils/lunsher.py (DroneKit)
    participant CSV as legitimate/data_trace_i.csv

    Ext->>SITL: lunsh_drone_kit_sitl(pos_list[0])
    Note over Ext: sleep 5 s
    Ext->>MPX: lunsh_mavproxy()
    MPX<<->>SITL: TCP 127.0.0.1:5760 & SITL 5501
    Note over Ext: sleep 10 s
    Ext->>MP: lunsh_mission_planner()
    MPX->>MP: UDP 127.0.0.1:14550
    Note over Ext: sleep 35 s
    Ext->>DK: lunsh_mission(i, pos_list)
    DK<<->>MPX: UDP 127.0.0.1:14552
    DK->>DK: Upload takeoff + waypoints + 2x home
    DK->>DK: Arm (GUIDED) & takeoff to 10 m
    DK->>DK: Switch to AUTO, sample at 1 Hz
    DK->>CSV: Write metadata + telemetry rows
    Ext->>Ext: pidof xterm -> kill each PID
```

### Timing Delays

The orchestrator uses fixed `time.sleep()` intervals between component launches so each process can bind its sockets and initialize before the next component connects:

| Step | Component | Wait Duration |
| --- | --- | --- |
| 1 | DroneKit-SITL (`copter`) | `5 s` |
| 2 | MAVProxy | `10 s` |
| 3 | Mission Planner (`mono`) | `35 s` |
| 4 | Autonomous mission & 1 Hz telemetry loop | Runs until final dummy waypoint |

## Network & MAVLink Port Topology

| Endpoint | Protocol | Producer / Role | Consumer |
| --- | --- | --- | --- |
| `127.0.0.1:5760` | TCP | DroneKit-SITL master MAVLink stream | MAVProxy (`--master`) |
| `127.0.0.1:5501` | UDP | DroneKit-SITL simulator control | MAVProxy (`--sitl`) |
| `127.0.0.1:14550` | UDP | MAVProxy `--out` stream 1 | Mission Planner (default GCS UDP port) |
| `127.0.0.1:14551` | UDP | MAVProxy `--out` stream 2 | Available for an auxiliary GCS or logger |
| `127.0.0.1:14552` | UDP | MAVProxy `--out` stream 3 | DroneKit script (`utils/lunsher.py`) |

## Mission Waypoint Structure

`Drone_manager.adds_square_mission(pos_list, aSize)` builds the MAVLink mission list in `MAV_FRAME_GLOBAL_RELATIVE_ALT`:

1. **Command 0 (`MAV_CMD_NAV_TAKEOFF`)**: Takeoff command at `10 m` relative altitude (ignored if the copter is already airborne after `arm_and_takeoff(10)`).
2. **Commands `1 .. N-1` (`MAV_CMD_NAV_WAYPOINT`)**: Each randomized waypoint in `pos_list[1:]`, using its latitude, longitude, and randomized altitude (`10–15 m`).
3. **Command `N` (`MAV_CMD_NAV_WAYPOINT`)**: Return-to-start waypoint using `pos_list[0]`.
4. **Command `N+1` (`MAV_CMD_NAV_WAYPOINT`)**: Duplicate of `pos_list[0]` acting as a **dummy sentinel waypoint**.

In `lunsh_mission()`, the telemetry polling loop checks `vehicle.commands.next` once per second and breaks as soon as `nextwaypoint == len(pos_list) + 1` (meaning the vehicle has reached the return-to-start waypoint and advanced its target to the final dummy waypoint).

## Module Reference

### `extractor.py`

Top-level orchestration script and region/mission generator.

- `get_pid(name)`: Runs `pidof <name>` via `subprocess.check_output` and returns the raw PID list.
- `mission(id, pos_list)`: Launches SITL, MAVProxy, and Mission Planner in sequence, invokes `lunsh_mission(id, pos_list)`, and kills all `xterm` PIDs upon completion.
- **Module-level execution loop**: Iterates `i` from `1` to `9999`, selects one of three geographic regions (`i < 3000`, `3000 <= i < 6000`, `i >= 6000`), generates `2–5` random waypoints inside that region's bounding box, and executes `mission(i, pos_list)`.

### `utils/lunsher.py`

Subprocess launchers, DroneKit mission runner, and CSV exporter.

- `lunsh_mission_planner()`: Spawns `python /home/abroot/Desktop/extractData/utils/lunsher_mission_planner.py` via `subprocess.Popen`.
- `lunsh_mavproxy()`: Spawns `python /home/abroot/Desktop/extractData/utils/lunsher_mavproxy.py` via `subprocess.Popen`.
- `lunsh_drone_kit_sitl(location='36.714032117441164,3.181058984340110,0,1')`: Spawns `python /home/abroot/Desktop/extractData/utils/lunsher_drone_kit_sitl.py <location>` via `subprocess.Popen`.
- `lunsh_mission(id, pos_list)`:
  - Connects to `udp:127.0.0.1:14552` with `wait_ready=True`.
  - Creates a `Drone_manager(vehicle)` instance, uploads waypoints, arms and takes off to `10 m`, switches to `AUTO`, and records `[alt, pitch, yaw, roll, lon, lat]` every second.
  - Closes the vehicle connection and writes `legitimate/data_trace_<id>.csv`.

### `utils/process.py`

Defines the `Drone_manager` wrapper around a DroneKit `Vehicle` instance.

| Method | Description |
| --- | --- |
| `__init__(vehicle)` | Stores the connected DroneKit `vehicle` instance. |
| `get_location_metres(original_location, dNorth, dEast)` | Offsets a `LocationGlobal` position by `dNorth` and `dEast` meters using a spherical Earth radius (`6378137.0 m`). |
| `get_distance_metres(aLocation1, aLocation2)` | Computes approximate ground distance in meters between two `LocationGlobal` points (based on ArduPilot autotest helpers). |
| `distance_to_current_waypoint()` | Returns ground distance in meters to the active mission waypoint, or `None` when `vehicle.commands.next == 0`. |
| `download_mission()` | Downloads mission items from the vehicle and blocks until ready. |
| `adds_square_mission(pos_list, aSize)` | Clears existing commands and uploads takeoff, intermediate waypoints (`pos_list[1:]`), and two return waypoints (`pos_list[0]`). Note: `aSize` is retained for signature compatibility and is currently unused. |
| `arm_and_takeoff(aTargetAltitude)` | Waits for `vehicle.is_armable`, switches to `GUIDED`, arms motors, calls `simple_takeoff(aTargetAltitude)`, and waits until relative altitude reaches at least `95%` of `aTargetAltitude`. |

### Launcher Helper Scripts

Each helper script opens its target process in a background `xterm` window:

- `utils/lunsher_drone_kit_sitl.py` (`os_lunsher_drone_kit_sitl()`): Runs `xterm -e dronekit-sitl copter --home=<arg1> &`.
- `utils/lunsher_mavproxy.py` (`os_lunsher_mavproxy()`): Runs `xterm -e mavproxy.py --master tcp:127.0.0.1:5760 --sitl 127.0.0.1:5501 --out 127.0.0.1:14550 --out 127.0.0.1:14551 --out 127.0.0.1:14552 &`.
- `utils/lunsher_mission_planner.py` (`os_lunsher__mission_planner()`): Runs `xterm -e mono ~/Desktop/MissionPlanner-latest/MissionPlanner.exe &`.
