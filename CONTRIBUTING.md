# Contributing to Mission Planner Data Extractor

Thank you for your interest in contributing to **extractor-data-from-missionPlanner**! Contributions of all kinds—bug fixes, portability improvements, documentation updates, and new simulation scenarios—are welcome.

## Ways to Contribute

Some high-impact areas where contributions are especially helpful:

- **Portability & configuration**: Replacing hardcoded file paths in `utils/lunsher.py` and `utils/lunsher_mission_planner.py` with relative paths, environment variables, or CLI flags.
- **Python 3 compatibility**: Updating `bytes`/`str` handling (such as `check_output(["pidof", "xterm"])` in `extractor.py`) and modernizing dependencies.
- **Process lifecycle safety**: Tracking spawned child PIDs directly instead of killing all `xterm` processes on the host.
- **Dataset features**: Supporting configurable flight regions, mission types/labels (`type` column), sampling frequencies, or additional MAVLink telemetry fields.
- **Documentation & tests**: Improving setup guides, adding unit tests for mission/geometry helpers, or documenting new workflows.

## Getting Started

1. **Fork the repository** on GitHub.
2. **Clone your fork** locally:

   ```bash
   git clone https://github.com/<your-username>/extractor-data-from-missionPlanner.git
   cd extractor-data-from-missionPlanner
   ```

3. **Create a feature branch** from `master`:

   ```bash
   git checkout -b feat/your-change-name
   ```

4. **Set up your development environment** by following the [Installation & Usage Guide](docs/installation-and-usage.md).

## Guidelines

### Code Style

- Follow [PEP 8](https://peps.python.org/pep-0008/) for Python formatting and naming in new or refactored code.
- Keep existing public function and CSV column semantics backwards-compatible unless a breaking change is clearly documented in the PR description and `docs/`.
- Prefer clear docstrings and inline comments where MAVLink commands, coordinate frames, or units (degrees, radians, meters) are involved.

### Files to Keep Out of Commits

When running simulations locally, MAVProxy and Python generate runtime artifacts. Please do **not** commit:

- Compiled bytecode files (`*.pyc`, `__pycache__/`)
- MAVProxy telemetry and parameter dumps (`mav.tlog`, `mav.tlog.raw`, `mav.parm`) unless intentionally updating reference logs
- Bulk generated CSV traces in `legitimate/` (keep only small representative samples if needed)

### Commit Messages

Write clear, concise commit messages describing what changed and why, for example:

- `fix: decode pidof output for Python 3 compatibility`
- `feat: load simulation regions from JSON config file`
- `docs: document MAVLink UDP port topology`

## Submitting a Pull Request

1. Ensure your branch is up to date with `master`.
2. Test your changes against a local DroneKit-SITL + MAVProxy simulation when modifying flight, mission, or launcher logic.
3. Update relevant documentation in `README.md` or `docs/` if you change configuration, CLI usage, or CSV output schema.
4. Open a Pull Request with:
   - A clear summary of the problem and solution
   - Notes on how you tested the changes (OS, Python version, DroneKit/MAVProxy versions)
   - Links to any related issues

## Reporting Issues

Before opening a new issue, please check existing issues and the [Troubleshooting Guide](docs/troubleshooting.md). When reporting a bug, include:

- Operating system and Python version
- Installed versions of `dronekit`, `dronekit-sitl`, `pymavlink`, `MAVProxy`, and `mono`
- Exact steps to reproduce and full terminal error output

## Community Standards

Please be respectful, constructive, and welcoming in all issue discussions, code reviews, and pull requests.

## License

By contributing to this repository, you agree that your contributions will be licensed under the [MIT License](LICENSE).
