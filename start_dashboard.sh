#!/bin/bash
#
# Start the Kosmos Proxi Telemetry Dashboard
#
# Usage:
#   ./start_dashboard.sh              # Auto-scan for robot
#   ./start_dashboard.sh -a XX:XX:XX  # Connect to specific address
#

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Prefer the project's Python environment and leave other sessions running.
python=python3
if [[ -x "$SCRIPT_DIR/.venv/bin/python" ]]; then
    python="$SCRIPT_DIR/.venv/bin/python"
fi
cd "$SCRIPT_DIR/tools" || exit 1
exec "$python" telemetry_receiver.py --gui "$@"
