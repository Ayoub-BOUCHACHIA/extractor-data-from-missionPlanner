# Troubleshooting & Known Limitations

This guide lists common issues encountered when running `extractor-data-from-missionPlanner`, along with known implementation caveats in the current codebase.

## Common Errors

### `No such file or directory` when launching SITL, MAVProxy, or Mission Planner

**Cause:** `utils/lunsher.py` hardcodes the absolute directory `/home/abroot/Desktop/extractData/utils/`, and `utils/lunsher_mission_planner.py` hardcodes `~/Desktop/MissionPlanner-latest/MissionPlanner.exe`.

**Fix:** Update those paths to point to your local repository checkout and Mission Planner executable (see [Installation & Usage — Configure Local Paths](installation-and-usage.md#2-configure-local-paths)).

---

### Python 3 Compatibility

**Error:** `TypeError: a bytes-like object is required, not 'str'`

**Cause:** In `extractor.py`, `get_pid('xterm')` calls `subprocess.check_output(["pidof", name])`, which returns `bytes` in Python 3, and then runs `list_pis.split(" ")`.

**Fix:** Either run with Python 2.7 (the original target environment) or decode the `check_output` result in `extractor.py`:

```python
def get_pid(name):
    return check_output(["pidof", name]).decode("utf-8").strip()
```

Note also that older versions of `dronekit` (e.g., `2.9.x`) may fail on Python 3.10+ because `collections.MutableMapping` moved to `collections.abc.MutableMapping`.

---

### `subprocess.CalledProcessError` from `pidof xterm`

**Cause:** If `xterm` is not installed or all `xterm` windows already closed before teardown, `pidof xterm` exits with status `1`, raising `CalledProcessError`.

**Fix:** Verify `xterm` is installed (`which xterm`), check that `DISPLAY` is set in your shell, and ensure the launcher scripts successfully spawned their `xterm` processes.

---

### `IOError` / `FileNotFoundError` writing `legitimate/data_trace_<id>.csv`

**Cause:** `utils/lunsher.py` opens `legitimate/data_trace_%d.csv` directly without creating the parent folder first.

**Fix:** Run from the repository root and make sure `legitimate/` exists (`mkdir -p legitimate`).

---

### DroneKit hangs on `Connecting to vehicle on: udp:127.0.0.1:14552`

**Causes & Checks:**
1. **Stale processes holding ports**: Check whether a previous `dronekit-sitl` or `mavproxy.py` process is still listening on TCP `5760` or UDP `5501`, `14550`, `14551`, `14552`:
   ```bash
   ss -tulnp | grep -E '5760|5501|14550|14551|14552'
   ```
2. **SITL binary first-run download**: The first time `dronekit-sitl copter` runs, it downloads the ArduCopter SITL binary, which can take longer than the 5-second sleep in `extractor.py`. Run `dronekit-sitl copter` once manually before starting `extractor.py` so the binary is cached locally.
3. **Slow machine startup**: Increase the `time.sleep(5)` / `time.sleep(10)` / `time.sleep(35)` values in `extractor.py` if SITL, MAVProxy, or Mission Planner need more time to initialize on your host.

---

### Mission Planner fails to open under Mono

**Cause:** Missing Mono GUI/WinForms packages or headless terminal without an X server (`DISPLAY` unset).

**Fix:**
- Install `mono-complete` (not just `mono-runtime`).
- Ensure `echo $DISPLAY` prints an active display (e.g., `:0`).
- If you do not need the Mission Planner GUI during batch extraction, comment out `lunsh_mission_planner()` and `time.sleep(35)` in `extractor.py`.

## Known Code Limitations & Quirks

- **Global `xterm` termination**: `extractor.py` terminates every `xterm` PID returned by `pidof xterm` after each mission. Do not keep unrelated `xterm` terminals open while running the extractor.
- **Swapped region dictionary keys**: In `extractor.py`, `region_1`, `region_2`, and `region_3` label latitude bounds as `'long_top'` / `'long_bottom'` and longitude bounds as `'lat_left'` / `'lat_right'`.
- **Dual interpretation of the 4th coordinate field**: Waypoint strings in `extractor.py` are formatted as `"lat,lon,0,alt"`. When `pos_list[0]` is passed to `dronekit-sitl copter --home=...`, SITL interprets the 4th value as initial heading/yaw (degrees), whereas `Drone_manager.adds_square_mission()` parses the 4th value as target waypoint altitude (meters).
- **Unused `aSize` argument**: `Drone_manager.adds_square_mission(pos_list, aSize)` accepts `aSize` (called with `50`), but the parameter is not used inside the method body.
- **CSV `attitude` column name & omitted `type` value**: See [Dataset Format — Schema Quirks](dataset-format.md#schema-quirks) for details on handling these when loading the generated CSVs.
