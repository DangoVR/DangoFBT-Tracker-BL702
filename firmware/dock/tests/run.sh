#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
mkdir -p build_tests
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -Iinclude \
    tests/core.c src/vio.c src/dock.c -o build_tests/core
build_tests/core
uv run --no-project --python 3.12 python tests/host.py
