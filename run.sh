#!/bin/bash
# Run a command in the Drake container, e.g. ./run.sh python tests/check_setup.py
# Meshcat (when a script starts it) is at http://localhost:7000
# NO_PORT=1 ./run.sh ...  skips the viewer port, so two runs can go side by side
cd "$(dirname "$0")" || exit 1
opts=(-i); [ -t 0 ] && opts+=(-t)
[ -z "$NO_PORT" ] && opts+=(-p 127.0.0.1:7000:7000)
exec docker run --rm "${opts[@]}" --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$PWD":/work "${IMAGE:-drake-peg}" "$@"
