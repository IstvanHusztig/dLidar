#!/usr/bin/env bash
# Builds the package that installs dLidar on a scanner (docs/releasing.md):
#
#   installer/make_package.sh          of a release: a commit of the branch
#                                      release with a version tag
#   installer/make_package.sh --test   of the working tree as it is, to try out
#
# Builds, runs the tests, and writes
# installer/packages/dlidar-<version>-arm64.tar.gz. Run it on the development Pi.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

stop() { echo "No package: $*" >&2; exit 1; }

test_package=no
case "${1:-}" in
"") ;;
--test) test_package=yes ;;
*) sed -n '2,10s/^# \{0,1\}//p' "$0" >&2; exit 2 ;;
esac

# The version the build puts into dLidar (cmake/dlidar_version.cmake).
version=$(git describe --always --dirty)
tag=$(git describe --exact-match --match 'v[0-9]*' 2>/dev/null || true)
if [ "$test_package" = no ]; then
    [ -n "$tag" ] || stop "this commit has no version tag (docs/releasing.md). To try it out: --test"
    git merge-base --is-ancestor HEAD release 2>/dev/null || stop "$tag is not on the branch release."
    [ "$version" = "$tag" ] || stop "there are uncommitted changes. To try them out: --test"
elif [ "$version" = "$tag" ] && [ -n "$tag" ]; then
    stop "this is the release $tag; build it without --test."
fi
[ "$(uname -m)" = aarch64 ] || stop "build it on the development Pi (this is $(uname -m))."
submodules=$(git submodule status)
! grep -q '^[-+U]' <<<"$submodules" || stop "the submodules are not at their commits: git submodule update --init --recursive"

[ -f build/build.ninja ] || cmake --preset ninja
cmake --build build
ctest --test-dir build --output-on-failure -j3
grep -qF "\"$version\"" build/generated/dlidar_version.h || stop "the build does not carry the version $version."

name=dlidar-$version
stage=$(mktemp -d)
trap 'rm -rf "$stage"' EXIT
dir=$stage/$name
mkdir -p "$dir/bin/lib" "$dir/systemd" "$dir/tools"
cp bin/dLidar "$dir/bin/"
cp bin/lib/liblaszip.so.* "$dir/bin/lib/"
cp systemd/dlidar.service systemd/*.rules "$dir/systemd/"
cp tools/pair.sh tools/phone_client.py "$dir/tools/"
cp installer/install.sh installer/lib.sh installer/settings.py installer/README.md "$dir/"
cp dlidar.toml "$dir/dlidar.toml.default"
echo "$version" > "$dir/VERSION"
(cd "$dir" && find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > "$stage/sums" && mv "$stage/sums" SHA256SUMS)

mkdir -p installer/packages
package=installer/packages/$name-arm64.tar.gz
tar -C "$stage" --owner=0 --group=0 --numeric-owner --sort=name -czf "$package.part" "$name"
mv "$package.part" "$package"
echo "Package: $package ($(du -h "$package" | cut -f1))"
