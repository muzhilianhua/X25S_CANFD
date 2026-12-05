#!/bin/sh
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_bin=$(mktemp /tmp/vaxor-tests.XXXXXX)
trap 'rm -f "$test_bin"' EXIT
"${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -pedantic \
  -fsanitize=address,undefined -fno-omit-frame-pointer \
  -I"$project_dir/lib/vaxor/src" "$project_dir/tests/test_vaxor.cpp" -o "$test_bin"
"$test_bin"
"${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -pedantic \
  -fsanitize=address,undefined -fno-omit-frame-pointer \
  -I"$project_dir/lib/vaxor/src" "$project_dir/tests/test_apps.cpp" -o "$test_bin"
"$test_bin"
"${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -pedantic \
  -I"$project_dir/include" -I"$project_dir/lib/ACAN2517FD/src" \
  "$project_dir/tests/test_timing.cpp" "$project_dir/lib/ACAN2517FD/src/ACAN2517FDSettings.cpp" -o "$test_bin"
"$test_bin"

# The real firmware against the 16-20mm protocol, limits and param defaults.
"${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -pedantic \
  -fsanitize=address,undefined -fno-omit-frame-pointer \
  -DARDUINO_USB_CDC_ON_BOOT=1 -DVAXOR_FAMILY_1620=1 \
  -I"$project_dir/tests/stubs" -I"$project_dir/include" \
  -I"$project_dir/lib/vaxor/src" -I"$project_dir/lib/ACAN2517FD/src" \
  "$project_dir/tests/test_main_loop.cpp" "$project_dir/lib/ACAN2517FD/src/ACAN2517FDSettings.cpp" -o "$test_bin"
echo "== main loop, 16-20mm build =="
"$test_bin"
for source in test_rx_timing test_log test_main_loop; do
  "${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -pedantic \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -DARDUINO_USB_CDC_ON_BOOT=1 \
    -I"$project_dir/tests/stubs" -I"$project_dir/include" \
    -I"$project_dir/lib/vaxor/src" -I"$project_dir/lib/ACAN2517FD/src" \
    "$project_dir/tests/$source.cpp" "$project_dir/lib/ACAN2517FD/src/ACAN2517FDSettings.cpp" -o "$test_bin"
  "$test_bin"
done
# Run the same queue stress under both memory/UB and thread-race sanitizers.
for sanitizer in address,undefined thread; do
  "${CXX:-c++}" -std=c++17 -g -O1 -Wall -Wextra -Werror -pedantic -pthread \
    -fsanitize="$sanitizer" -fno-omit-frame-pointer -DACAN2517FD_HOST_TEST=1 \
    -I"$project_dir/tests/stubs" -I"$project_dir/lib/ACAN2517FD/src" \
    "$project_dir/tests/test_rx_queue.cpp" -o "$test_bin"
  TSAN_OPTIONS=halt_on_error=1 "$test_bin"
done
