#!/bin/bash
# Build and run the host tests against the sketch folder ../arduino/lab4/.
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${BUILD_DIR:-$HERE/.build}"
mkdir -p "$BUILD_DIR"
g++ -std=c++17 -Wall -I "$HERE/stubs" -o "$BUILD_DIR/test_lab4" "$HERE/test_lab4.cpp"
"$BUILD_DIR/test_lab4"
