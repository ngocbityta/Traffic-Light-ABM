#!/bin/sh
# Run from any directory. Print the isolated project path on success.
set -eu
paper=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
repo=$(git -C "$paper" rev-parse --show-toplevel)
revision=27286d775915ea4a8407da18b592087fe580f18e
stage=$(mktemp -d "${TMPDIR:-/tmp}/gama-paper.XXXXXXXX")
git -C "$repo" archive -o "$stage/sources.tar" "$revision" python-simulation validation
tar -xf "$stage/sources.tar" -C "$stage"
mkdir -p "$stage/manuscript/elsevier"
cp "$paper"/*.py "$paper"/*.csv "$stage/manuscript/elsevier/"
printf '%s\n' "$revision" > "$stage/SIMULATOR_REVISION"
printf '%s\n' "$stage"
