#!/bin/bash
# One-time setup: build the ARGoS plugin, create the Python environment,
# generate the default 50-drone show, and run a short smoke test.
set -euo pipefail
cd "$(dirname "$0")"

command -v argos3 >/dev/null || { echo "argos3 not found: install ARGoS first"; exit 1; }
command -v bzzc   >/dev/null || { echo "bzzc not found: install Buzz first"; exit 1; }

echo "== Building plugin"
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release >/dev/null
cmake --build build -j"$(nproc)"

echo "== ORCA solver test"
ctest --test-dir build --output-on-failure

echo "== Python environment (.venv)"
if [ ! -x .venv/bin/python ]; then
  python3 -m venv .venv
fi
.venv/bin/pip install -q -r tools/requirements.txt

echo "== Default show"
.venv/bin/python tools/gen_formations.py --drones 50 \
  --shapes ring,sphere,heart,helix,box,wall,wave,land \
  --out formations/show50.csv --plot

echo "== Smoke test (10 s, headless)"
.venv/bin/python tools/run.py buzz/template.bzz --name smoke_test --duration 10

echo "Setup complete."
