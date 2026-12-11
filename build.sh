#!/usr/bin/env bash
# Builds and runs the tests, then the full verification matrix. Static linking keeps the binaries self-contained
# (and works around a MinGW runtime link problem seen on Windows).
set -e
mkdir -p build
CXX=${CXX:-g++}
$CXX -O2 -std=c++20 -Wall -Wextra -static -o build/tests tests/tests.cpp
$CXX -O2 -std=c++20 -Wall -Wextra -static -o build/relay_sim src/main.cpp
./build/tests
./build/relay_sim "$@"
