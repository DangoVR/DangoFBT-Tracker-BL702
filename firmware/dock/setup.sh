#!/bin/sh
# Fetch only the dependencies of the independent Dock project.
set -eu
cd "$(dirname "$0")/../.."
mkdir -p dl

checkout() {
    if [ ! -e "$1" ]; then
        git clone --depth=1 --branch "$2" "$3" "$1"
    fi
    if [ "$(git -C "$1" rev-parse HEAD)" != "$4" ]; then
        echo "Unexpected revision in $1. Leaving the existing checkout intact." >&2
        exit 1
    fi
}

checkout dl/pico-sdk 2.3.0 https://github.com/raspberrypi/pico-sdk.git \
    98a542c1a62fb549ffb5d66a3e5892b06276b670
if [ ! -e dl/pico-sdk/lib/tinyusb/.git ]; then
    git -C dl/pico-sdk submodule update --init --depth=1 lib/tinyusb
fi
test "$(git -C dl/pico-sdk/lib/tinyusb rev-parse HEAD)" = 86ad6e56c1700e85f1c5678607a762cfe3aa2f47
checkout dl/CMSIS-DAP v2.1.2 https://github.com/ARM-software/CMSIS-DAP.git \
    1fd47bed772ea40923472c90dfe11516e76033ee
