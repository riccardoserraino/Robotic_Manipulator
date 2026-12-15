#!/usr/bin/env bash
# Creates the "walterai" virtual environment (once) and installs requirements.txt
set -e
cd "$(dirname "$0")"
if [ ! -x walterai/bin/python ]; then python3 -m venv walterai; fi
walterai/bin/python -m pip install --upgrade pip
walterai/bin/python -m pip install -r requirements.txt
echo
echo "Done. Activate with:  source walterai/bin/activate"
