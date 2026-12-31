#!/usr/bin/env bash
# The calibration solver's .venv (numpy, scipy, pillow), isolated from ROS 2's Python paths.
set -euo pipefail
cd "$(dirname "$0")"
command -v uv >/dev/null || { echo "uv not found"; exit 1; }
env -u PYTHONPATH uv sync --extra dev "$@"
site="$(env -u PYTHONPATH .venv/bin/python -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')"
cat > "$site/_aeromosaix_ros_isolation.pth" <<'PTH'
import sys; sys.path[:] = [p for p in sys.path if not p.startswith('/opt/ros/')]
PTH
echo "ready: $(pwd)/.venv ($(.venv/bin/python --version)); ROS paths isolated"
