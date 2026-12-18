#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
mkdir -p build
"${CXX:-c++}" -O2 -std=c++17 -Wall -Wextra -Werror -pedantic -Iinclude tests/controller.cpp -o build/controller
./build/controller
python3 -B tests/verify.py results
(cd results && shasum -a 256 -c SHA256SUMS)
