#!/usr/bin/env bash
# Run from an Ubuntu desktop terminal: bash scripts/run_system.sh
set -euo pipefail
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ $# -eq 0 ]]; then
    exec bash "$project_dir/scripts/run_gui.sh"
fi
# Keep the former supervisor (and its timeout flags) for known-map inspection.
if [[ "$1" == "--inspection" ]]; then shift; fi
exec python3 "$project_dir/scripts/system_supervisor.py" "$@"
