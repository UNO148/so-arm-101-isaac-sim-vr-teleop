#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")"
export ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-$HOME/isaac_sim_6.0}"
if [[ ! -x "$ISAAC_SIM_ROOT/python.sh" ]]; then
    echo "Check ISAAC_SIM_ROOT. Cannot run $ISAAC_SIM_ROOT/python.sh" >&2
    exit 1
fi

exec "$ISAAC_SIM_ROOT/python.sh" "$PWD/teleop.py" "$@"
