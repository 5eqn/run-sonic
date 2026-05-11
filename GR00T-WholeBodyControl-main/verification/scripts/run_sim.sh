#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/../.."
exec .venv_sim/bin/python gear_sonic/scripts/run_sim_loop.py
