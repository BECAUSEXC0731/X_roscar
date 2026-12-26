#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
bin=$(mktemp)
trap 'rm -f "$bin"' EXIT
g++ -std=c++17 -O1 -Wall -Wextra -Itest/host/stubs -Isrc -Iinclude -Ilib/Kinematics -Ilib/Pidcontraller test/host/regression.cpp -o "$bin"
"$bin"
g++ -std=c++17 -O1 -Wall -Wextra -Iinclude test/host/udp.cpp -o "$bin"
"$bin"
