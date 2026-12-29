#!/bin/sh
# Unit tests; needs only a C++20 compiler
set -e
cd "$(dirname "$0")/.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
${CXX:-g++} -std=c++20 -g -fsanitize=address,undefined -Wall -Wextra -I components/dp100 \
  tests/test_driver.cpp components/dp100/driver.cpp -o "$out/test"
"$out/test"
