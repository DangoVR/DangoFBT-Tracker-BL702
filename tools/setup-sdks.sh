#!/bin/sh
# Fetch fixed SDK snapshots. Never reset a checkout or discard local edits.
set -eu
cd "$(dirname "$0")/.."
checkout() {
    name=$1
    revision=$2
    if [ ! -e "$name" ]; then
        tmp=$(mktemp -d "./.$name.XXXXXXXX")
        trap 'rm -rf "$tmp"' EXIT
        git init -q "$tmp"
        git -C "$tmp" remote add origin "https://github.com/bouffalolab/$name.git"
        git -C "$tmp" fetch --depth=1 --filter=blob:none origin "$revision"
        git -C "$tmp" sparse-checkout set --no-cone --stdin < "patches/$name.sparse"
        git -C "$tmp" checkout -q --detach "$revision"
        mv "$tmp" "$name"
        trap - EXIT
    fi
    if [ ! -d "$name/.git" ] || [ "$(git -C "$name" rev-parse HEAD)" != "$revision" ]; then
        echo "Expected $name at $revision. Move the existing directory aside before retrying." >&2
        exit 1
    fi
    echo "$name at $revision"
}

checkout bouffalo_sdk eba87edced5a03ce8bcad8cf6002494982f83a5f
checkout bl_iot_sdk edcf613f073d3ef7d2f290d7c285b69be35da75b
patch=../patches/bouffalo_sdk-local.patch
if git -C bouffalo_sdk apply --reverse --check "$patch" 2>/dev/null; then
    echo "BL702 patch already applied"
else
    git -C bouffalo_sdk apply --check "$patch"
    git -C bouffalo_sdk apply "$patch"
fi
for file in bouffalo_sdk/project.build bl_iot_sdk/components/network/lmac154/lib/liblmac154.a \
            bl_iot_sdk/components/platform/soc/bl702/bl702_rf/lib/libbl702_rf.a; do
    [ -f "$file" ] || { echo "Incomplete SDK checkout, missing $file" >&2; exit 1; }
done
