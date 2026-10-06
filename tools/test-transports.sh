#!/usr/bin/env bash
set -euo pipefail
repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
test_dir=$(mktemp -d)
trap 'rm -rf -- "$test_dir"' EXIT
for test_source in "$repo_dir"/tests/*_test.cpp; do
  test_name=$(basename -- "$test_source" .cpp)
  sources=("$test_source")
  case "$test_name" in
    ble_cadence_test) sources+=("$repo_dir/esphome/components/ble_cadence/ble_cadence.cpp") ;;
    ant_cycling_test) sources+=("$repo_dir/esphome/components/ant_cycling/ant_cycling.cpp") ;;
    xiao_ant_test) sources+=("$repo_dir/esphome/components/xiao_ant/xiao_ant.cpp") ;;
  esac
  "${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$repo_dir/tests/stubs" -I"$repo_dir" -I"$repo_dir/esphome/components/xiao_ant" \
    "${sources[@]}" -o "$test_dir/$test_name"
  ASAN_OPTIONS="${ASAN_OPTIONS:-detect_leaks=0}" "$test_dir/$test_name"
done
