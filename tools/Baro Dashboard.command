#!/bin/bash
# Double-click to open the live Pixhawk barometer dashboard.
cd "$(dirname "$0")"
if pgrep -xq QGroundControl; then
  echo "QGroundControl is open and holds the USB port. Close it, then run this again."
  read -n1 -p "Press any key to close..."; exit 1
fi
for PY in "$HOME/PX4-Autopilot/.venv/bin/python" "$HOME/capstone_sim/.venv/bin/python" python3 "$HOME/anaconda3/bin/python" "$HOME/opt/anaconda3/bin/python"; do
  if command -v "$PY" >/dev/null 2>&1 && "$PY" -c "import pymavlink, matplotlib" 2>/dev/null; then
    echo "Using $PY"
    exec "$PY" baro_dashboard.py "$@"
  fi
done
echo "No Python with pymavlink + matplotlib found. Install: pip install pymavlink matplotlib"
read -n1 -p "Press any key to close..."
