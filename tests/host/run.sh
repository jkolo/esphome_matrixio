#!/bin/sh
# Host tests of the parts that do not depend on ESPHome, all at once: tests/host/run.sh
set -u
here=$(cd "$(dirname "$0")" && pwd)
src="$here/../../esphome/components/matrixio"
out=$(mktemp -d "${TMPDIR:-/tmp}/matrixio_test.XXXXXX")
trap 'rm -rf "$out"' EXIT
for test in "$here"/test_*.cpp; do
  name=$(basename "$test" .cpp)
  {
    g++ -pthread -std=gnu++20 -O2 -Wall -Wextra -Werror -I"$src" -o "$out/$name" "$test" && "$out/$name" ||
      touch "$out/failed"
  } > "$out/$name.log" 2>&1 &
done
wait
cat "$out"/*.log
[ ! -e "$out/failed" ]
