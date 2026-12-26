#!/usr/bin/env bash
# Lays out the package's folder: what is in it and where. Used by
# make_package.sh, and by the tests with a stand-in program.
#
#   stage_package.sh PROGRAM LIBRARY VERSION OUT_DIR
set -euo pipefail
[ $# = 4 ] || { sed -n '2,5s/^# \{0,1\}//p' "$0" >&2; exit 2; }
program=$1 library=$2 version=$3 out=$4
repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

mkdir -p "$out/bin/lib" "$out/systemd" "$out/tools"
cp "$program" "$out/bin/dLidar"
cp "$library" "$out/bin/lib/"
cp "$repo"/systemd/dlidar.service "$repo"/systemd/*.rules "$out/systemd/"
cp "$repo/tools/pair.sh" "$repo/tools/phone_client.py" "$out/tools/"
cp "$repo"/installer/{install.sh,lib.sh,settings.py,announcement.py,README.md} "$out/"
cp "$repo/dlidar.toml" "$out/dlidar.toml.default"
echo "$version" > "$out/VERSION"
cd "$out"
sums=$(find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum)
echo "$sums" > SHA256SUMS
