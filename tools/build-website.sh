#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
dest=build/website
mkdir -p "$dest"
cp website/* build/wasm/contour.wasm "$dest/"
cat LICENSE RIGHTS.md licenses/*.txt website/FONT-LICENSE.txt > "$dest/notices.txt"
