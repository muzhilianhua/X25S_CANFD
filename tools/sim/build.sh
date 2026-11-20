#!/bin/sh
# Build the pty simulator: real firmware + host stubs + bench motor model.
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
"${CXX:-c++}" -std=c++17 -O2 -Wall -Wextra -DARDUINO_USB_CDC_ON_BOOT=1 \
  -I"$project_dir/tests/stubs" -I"$project_dir/include" \
  -I"$project_dir/lib/vaxor/src" -I"$project_dir/lib/ACAN2517FD/src" \
  "$project_dir/tools/sim/sim.cpp" "$project_dir/lib/ACAN2517FD/src/ACAN2517FDSettings.cpp" \
  -o "$project_dir/tools/sim/x25s-sim"
echo "built $project_dir/tools/sim/x25s-sim"
