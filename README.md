# Mission Planner Data Extractor

Automated UAV flight-simulation and telemetry dataset generator built on **DroneKit-SITL**, **MAVProxy**, **Mission Planner**, and **DroneKit-Python**.

This tool repeatedly spawns simulated ArduCopter missions across predefined geographic regions, flies each randomized multi-waypoint route autonomously, records 1 Hz flight telemetry (altitude, attitude, and GPS coordinates), and exports each flight trace to a CSV file under `legitimate/`.

## Features

- **End-to-end simulation orchestration**: Automatically launches ArduCopter SITL, MAVProxy, Mission Planner (via Mono), and the DroneKit mission controller for each run, then tears down the simulation terminals on completion.
- **Multi-region randomized missions**: Generates up to 9,999 randomized flight plans across 3 geographic regions (each with 2–5 random waypoints and randomized altitudes between 10 m and 15 m).
- **Automated telemetry extraction**: Samples relative altitude, pitch, yaw, roll, longitude, and latitude once per second during autonomous (`AUTO`) flight.
- **Structured CSV dataset output**: Saves each mission trace as `legitimate/data_trace_<id>.csv` with start/end position metadata followed by time-series flight data, suitable for UAV trajectory analysis, anomaly detection, or machine learning datasets.

## Architecture Overview

```mermaid
flowchart LR
    A[extractor.py] -->|spawns| B[DroneKit-SITL<br/>ArduCopter]
    A -->|spawns| C[MAVProxy]
    A -->|spawns| D[Mission Planner<br/>via Mono]
    A -->|runs mission| E[utils/lunsher.py<br/>DroneKit + Drone_manager]

    B <-->|TCP 127.0.0.1:5760<br/>SITL 127.0.0.1:5501| C
    C -->|UDP 127.0.0.1:14550| D
    C -->|UDP 127.0.0.1:14552| E
    E -->|writes 1 Hz CSV| F[legitimate/data_trace_N.csv]
```

See [docs/architecture.md](docs/architecture.md) for the full lifecycle, network topology, and module reference.

## Repository Structure

```text
extractor-data-from-missionPlanner/
├── extractor.py                        # Main loop generating regions, waypoints, and missions
├── utils/
│   ├── __init__.py
│   ├── lunsher.py                      # Subprocess launchers, DroneKit mission runner, CSV writer
│   ├── process.py                      # Drone_manager helper class (takeoff, waypoints, distances)
│   ├── lunsher_drone_kit_sitl.py       # Launches DroneKit-SITL in xterm
│   ├── lunsher_mavproxy.py             # Launches MAVProxy in xterm
│   └── lunsher_mission_planner.py      # Launches Mission Planner under Mono in xterm
├── legitimate/
│   ├── data_trace_1.csv                # Sample extracted telemetry trace (mission 1)
│   └── data_trace_2.csv                # Sample extracted telemetry trace (mission 2)
├── docs/                               # Detailed documentation
├── mav.parm                            # Sample ArduCopter SITL parameter dump
├── mav.tlog / mav.tlog.raw             # Sample MAVProxy telemetry logs
├── CONTRIBUTING.md                     # Contribution guidelines
└── LICENSE                             # MIT License
```

## Prerequisites

- **OS**: Linux with an X11 display environment (uses `xterm`, `pidof`, `kill`, and `clear`)
- **System packages**: `xterm`, `mono-complete` (to run `MissionPlanner.exe`)
- **Ground Control Station**: [Mission Planner](https://ardupilot.org/planner/) installed locally
- **Python**: Python 2.7 (original target environment; see [Troubleshooting](docs/troubleshooting.md) for Python 3 compatibility notes)
- **Python packages**:
  - `dronekit`
  - `dronekit-sitl`
  - `pymavlink`
  - `MAVProxy`

## Quick Start

> **Important:** Before running, update the hardcoded paths in [`utils/lunsher.py`](utils/lunsher.py) (`/home/abroot/Desktop/extractData/utils/...`) and [`utils/lunsher_mission_planner.py`](utils/lunsher_mission_planner.py) (`~/Desktop/MissionPlanner-latest/MissionPlanner.exe`) to match your local installation paths.

1. **Clone the repository**:

   ```bash
   git clone https://github.com/Ayoub-BOUCHACHIA/extractor-data-from-missionPlanner.git
   cd extractor-data-from-missionPlanner
   ```

2. **Install Python dependencies**:

   ```bash
   pip install dronekit dronekit-sitl pymavlink MAVProxy
   ```

3. **Ensure the output directory exists**:

   ```bash
   mkdir -p legitimate
   ```

4. **Run the extractor**:

   ```bash
   python extractor.py
   ```

Each completed mission writes a new CSV file to `legitimate/data_trace_<id>.csv`.

> **Warning:** At the end of every mission, `extractor.py` terminates all running `xterm` processes (`pidof xterm` → `kill`). Close or avoid relying on unrelated `xterm` sessions while the script is running.

## Output CSV Format

Each file in `legitimate/data_trace_<id>.csv` consists of a 2-row mission metadata header followed by a 1 Hz telemetry table:

```csv
position_start_x,position_start_y,position_end_x,position_end_y,type
3.1843999,36.7159471,3.1843998,36.7158508
attitude,pitch,yaw,roll,lon,lat
9.67,0.004064579028636217,0.23211881518363953,0.0002539370325393975,3.1843999,36.7159471
9.89,0.007128597237169743,0.7306807041168213,0.12960678339004517,3.1844017,36.7159458
```

Note that the first telemetry column is labeled `attitude` in the CSV header, while its values represent **relative altitude** (`vehicle.location.global_relative_frame.alt`, in meters). Full schema details and Python loader snippets are available in [docs/dataset-format.md](docs/dataset-format.md).

## Documentation

- [Documentation Index](docs/README.md)
- [Architecture & Module Reference](docs/architecture.md)
- [Installation & Usage Guide](docs/installation-and-usage.md)
- [Dataset Format & Parsing Guide](docs/dataset-format.md)
- [Troubleshooting & Known Limitations](docs/troubleshooting.md)

## Contributing

Contributions are welcome! Please read [CONTRIBUTING.md](CONTRIBUTING.md) before submitting a pull request.

## License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.
