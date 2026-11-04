#!/usr/bin/env bash
# Run from an Ubuntu desktop terminal: bash scripts/run_system.sh
set -euo pipefail
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec python3 "$project_dir/scripts/system_supervisor.py" "$@"
