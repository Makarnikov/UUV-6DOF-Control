#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
mkdir -p build
if [[ ! -f build/libHydrostaticsDemo.so || hydrostatics_demo.cpp -nt build/libHydrostaticsDemo.so ]]; then
  g++ -shared -fPIC -std=c++17 -Wall -Wextra -Wpedantic hydrostatics_demo.cpp -o build/libHydrostaticsDemo.so $(pkg-config --cflags --libs gz-sim8 gz-plugin2)
fi
PYTHONPATH=../python ../../.venv/bin/python generate_hydrostatics_world.py > build/hydrostatics.sdf
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_PARTITION="uuv_demo_$$"
exec gz sim -r "$@" "$PWD/build/hydrostatics.sdf"
