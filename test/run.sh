#!/usr/bin/env bash
# Builds the library on the host and runs the regression tests.
# Usage: test/run.sh [path/to/src]   (default: src, relative to the repository root)
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
SRC="${1:-src}"
BIN="$(mktemp -d)"
trap 'rm -rf "$BIN"' EXIT
"${CXX:-g++}" -std=c++14 -O2 -Wall -Wextra -Werror -I research/sim -I "$SRC" \
    test/test_regression.cpp "$SRC/AutoTunePID.cpp" -o "$BIN/test_regression"
"$BIN/test_regression"
