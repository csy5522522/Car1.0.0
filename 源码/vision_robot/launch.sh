#!/bin/sh
set -eu
cd "$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)"
if [ -x .venv-yolo/bin/python ]; then
    exec .venv-yolo/bin/python -u vision_app.py "$@"
fi
exec python3 -u vision_app.py "$@"
