# Dataset Format & Parsing Guide

Each completed simulated flight produces a single CSV file at `legitimate/data_trace_<id>.csv`, where `<id>` is the integer mission counter from `extractor.py` (starting at `1`).

Two sample traces are included in the repository:

- `legitimate/data_trace_1.csv` — 112 telemetry samples (115 total lines)
- `legitimate/data_trace_2.csv` — 203 telemetry samples (206 total lines)

## File Structure

Every CSV file consists of two sections: a **2-row mission summary header** followed by a **time-series telemetry table**.

```csv
position_start_x,position_start_y,position_end_x,position_end_y,type
3.1843999,36.7159471,3.1843998,36.7158508
attitude,pitch,yaw,roll,lon,lat
9.67,0.004064579028636217,0.23211881518363953,0.0002539370325393975,3.1843999,36.7159471
9.89,0.007128597237169743,0.7306807041168213,0.12960678339004517,3.1844017,36.7159458
9.98,-0.12272987514734268,1.5650413036346436,0.0948815792798996,3.1844099,36.7159397
```

### Section 1: Mission Metadata (Rows 1–2)

Row 1 lists the metadata column names; Row 2 contains the summary values derived from the first (`data_trace[0]`) and last (`data_trace[-1]`) recorded samples.

| Column | Source Expression (`utils/lunsher.py`) | Type | Units | Description |
| --- | --- | --- | --- | --- |
| `position_start_x` | `data_trace[0][4]` | `float` | decimal degrees | Starting **longitude** |
| `position_start_y` | `data_trace[0][5]` | `float` | decimal degrees | Starting **latitude** |
| `position_end_x` | `data_trace[-1][4]` | `float` | decimal degrees | Ending **longitude** |
| `position_end_y` | `data_trace[-1][5]` | `float` | decimal degrees | Ending **latitude** |
| `type` | *(omitted in current writer)* | — | — | Reserved label column (e.g., `1` for legitimate); see [Schema Quirks](#schema-quirks) |

### Section 2: Flight Telemetry Time Series (Rows 3+)

Row 3 is the column header, and Rows 4 through EOF contain telemetry readings sampled at approximately **1 Hz** (`time.sleep(1)` between reads) throughout the `AUTO` mission.

| Column Header | DroneKit Attribute | Type | Units | Description |
| --- | --- | --- | --- | --- |
| `attitude` | `vehicle.location.global_relative_frame.alt` | `float` | meters (m) | **Altitude** relative to the home location (see note below) |
| `pitch` | `vehicle.attitude.pitch` | `float` | radians (rad) | Pitch angle (nose up/down) |
| `yaw` | `vehicle.attitude.yaw` | `float` | radians (rad) | Yaw / heading angle |
| `roll` | `vehicle.attitude.roll` | `float` | radians (rad) | Roll / bank angle |
| `lon` | `vehicle.location.global_relative_frame.lon` | `float` | decimal degrees | WGS-84 longitude |
| `lat` | `vehicle.location.global_relative_frame.lat` | `float` | decimal degrees | WGS-84 latitude |

## Schema Quirks

Keep these implementation details in mind when building downstream parsers or ML pipelines:

1. **`attitude` header stores altitude**: In `utils/lunsher.py`, the first telemetry column is named `attitude`, but the recorded value is `vehicle.location.global_relative_frame.alt` (relative altitude in meters, typically starting near `9.5–10 m` right after takeoff).
2. **Missing value for `type` on Row 2**: Row 1 has 5 headers (`...,type`), while Row 2 writes only 4 values (`[start_lon, start_lat, end_lon, end_lat]`) because the 5-value writer line is commented out in `utils/lunsher.py`.
3. **Longitude comes before latitude**: Both the metadata (`x` = longitude, `y` = latitude) and the telemetry columns (`lon,lat`) order longitude first, whereas `extractor.py` waypoint strings use `lat,lon,0,alt`.
4. **No explicit timestamp column**: Samples are ordered chronologically at ~1-second intervals (`time.sleep(1)` plus minor loop/IO overhead).
5. **Line endings**: Files written by Python's `csv.writer` use CRLF (`\r\n`) line endings.

## Parsing Examples

### Python Standard Library (`csv`)

```python
import csv


def load_trace(path):
    with open(path, "r", newline="") as f:
        reader = csv.reader(f)
        meta_header = next(reader)
        meta_values = next(reader)
        metadata = dict(zip(meta_header, [float(v) for v in meta_values]))

        trace_header = next(reader)
        # Rename 'attitude' -> 'altitude' for clarity
        trace_header = ["altitude" if c == "attitude" else c for c in trace_header]

        samples = [
            dict(zip(trace_header, [float(v) for v in row]))
            for row in reader
            if row
        ]
    return metadata, samples


meta, samples = load_trace("legitimate/data_trace_1.csv")
print("Metadata:", meta)
print("Sample count:", len(samples))
print("First sample:", samples[0])
```

### Pandas

```python
import pandas as pd

# Skip the 2-row mission metadata header and load the telemetry table directly
df = pd.read_csv("legitimate/data_trace_1.csv", skiprows=2)
df = df.rename(columns={"attitude": "altitude"})
print(df.head())
```

## Companion MAVProxy Artifacts

When MAVProxy runs in the repository working directory, it also generates standard MAVLink files alongside the CSV output:

- **`mav.parm`**: Snapshot of ArduCopter SITL parameters (526 parameters in the included sample).
- **`mav.tlog`** / **`mav.tlog.raw`**: Binary MAVLink telemetry logs captured by MAVProxy during simulation runs. These can be replayed in Mission Planner or inspected with `pymavlink` (`mavlogdump.py`).
