#!/usr/bin/env bash
# Packages the module for the Viam registry. The module runs from source with a
# venv made on the robot (see run.sh), because agibot_gdk is a native extension
# for the robot's own Python.
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p dist
tar -czf dist/archive.tar.gz --exclude='__pycache__' run.sh requirements.txt meta.json src third_party
