#!/bin/sh
# Build the pty simulator: real firmware + host stubs + bench motor model.
#   bash tools/sim/build.sh        -> tools/sim/x25s-sim (25-30mm protocol)
#   X20=1 bash tools/sim/build.sh  -> tools/sim/x20-sim  (16-20mm protocol and limits;
#                                     the motor model is still the X25S bench fit)
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
name=x25s-sim
family=""
if [ "${X20:-0}" = "1" ]; then name=x20-sim; family="-DVAXOR_FAMILY_1620=1"; fi
"${CXX:-c++}" -std=c++17 -O2 -Wall -Wextra -DARDUINO_USB_CDC_ON_BOOT=1 $family \
  -I"$project_dir/tests/stubs" -I"$project_dir/include" \
  -I"$project_dir/lib/vaxor/src" -I"$project_dir/lib/ACAN2517FD/src" \
  "$project_dir/tools/sim/sim.cpp" "$project_dir/lib/ACAN2517FD/src/ACAN2517FDSettings.cpp" \
  -o "$project_dir/tools/sim/$name"
echo "built $project_dir/tools/sim/$name"
