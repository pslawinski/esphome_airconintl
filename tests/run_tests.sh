#!/usr/bin/env bash
# Runs the host tests.
#
#   tests/run_tests.sh                 protocol tests only (needs g++)
#   tests/run_tests.sh --sim [TAG]     also the end-to-end simulation, built against
#                                      ESPHome TAG (default 2026.11.1; cloned to
#                                      .esphome-src/ on first use)
set -euo pipefail
cd "$(dirname "$0")/.."
BUILD=build/tests
mkdir -p "$BUILD"

echo "== protocol tests"
g++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -o "$BUILD/test_protocol" tests/test_protocol.cpp
"$BUILD/test_protocol"

if [[ "${1:-}" != "--sim" ]]; then
  exit 0
fi

TAG="${2:-2026.11.1}"
SRC=".esphome-src/$TAG"
if [[ ! -d "$SRC" ]]; then
  git clone -q --depth 1 -b "$TAG" https://github.com/esphome/esphome "$SRC"
fi
E="$SRC/esphome"
OBJ="$BUILD/esphome-$TAG"
mkdir -p "$OBJ"
FLAGS=(-std=gnu++20 -DUSE_HOST -O0 -g -w -fsanitize=address,undefined -Itests/sim/include -I"$SRC")

echo "== building ESPHome $TAG core for host"
for f in $(ls "$E"/core/*.cpp | grep -v -e color.cpp -e log.cpp) \
         $(ls "$E"/components/host/*.cpp | grep -v -e hal.cpp -e core.cpp) \
         "$E"/components/climate/*.cpp "$E"/components/sensor/*.cpp \
         "$E"/components/uart/uart.cpp "$E"/components/uart/uart_component.cpp; do
  o="$OBJ/o_$(basename "$(dirname "$f")")_$(basename "$f").o"
  [[ -f "$o" ]] || g++ "${FLAGS[@]}" '-DUSE_ESPHOME_HOST_MAC_ADDRESS={2,0,0,0,0,1}' -c "$f" -o "$o"
done

echo "== simulation"
g++ "${FLAGS[@]}" -I. tests/sim/sim_test.cpp "$OBJ"/*.o -o "$BUILD/sim_test"
ASAN_OPTIONS=detect_leaks=0 "$BUILD/sim_test" "${@:3}"
