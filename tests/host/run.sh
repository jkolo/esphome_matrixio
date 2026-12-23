#!/bin/sh
# Host tests of the parts that do not depend on ESPHome: tests/host/run.sh
set -eu
here=$(cd "$(dirname "$0")" && pwd)
src="$here/../../esphome/components/matrixio"
out=$(mktemp -d "${TMPDIR:-/tmp}/matrixio_test.XXXXXX")
trap 'rm -rf "$out"' EXIT
for test in "$here"/test_*.cpp; do
  name=$(basename "$test" .cpp)
  g++ -std=gnu++20 -O2 -Wall -Wextra -Werror -I"$src" -o "$out/$name" "$test"
  "$out/$name"
done
