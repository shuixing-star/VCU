#!/bin/sh
# Run from any directory. Optional arguments are paths to the 50 and 200 rpm ASC files.
set -eu
root=$(CDPATH= cd -- "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
"${CC:-cc}" -std=c99 -Wall -Wextra -Werror -I"$root/Protocol/Inc" \
    -c "$root/Protocol/Src/greencontrol.c" -o "$tmp/gc.o"
"${CXX:-c++}" -std=c++14 -Wall -Wextra -Werror -I"$root/Protocol/Inc" -I"$root/App/Inc" \
    "$root/tests/test_greencontrol_port.cpp" "$tmp/gc.o" -o "$tmp/check"
"$tmp/check" "$@"
