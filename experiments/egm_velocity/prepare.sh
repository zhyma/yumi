#!/usr/bin/env bash
# Restore the isolated V1 source layout without copying the dependency or build tree into git.
set -eo pipefail
lab=$(dirname "$(realpath "$0")")
repo=$(realpath "$lab/../..")
dep=$(realpath "${1:-$repo/dependencies/egm/abb_libegm}")
pin=$(awk '/version:/ {print $2}' "$repo/dependencies/yumi_egm.repos")
[[ -n "$pin" && "$(git -C "$dep" rev-parse HEAD)" == "$pin" && -z "$(git -C "$dep" status --porcelain)" ]] ||
    { echo "Expected a clean abb_libegm checkout at $pin" >&2; exit 1; }
cd "$lab/outputs/V1"
mkdir -p src/yumi "$lab/work"/{v1,field,cart,next,resume,round2-050}
link_source() {
    if [[ ! -e "$2" && ! -L "$2" ]]; then ln -s "$1" "$2"; fi
    [[ "$(realpath "$2")" == "$1" ]] || { echo "Check existing path $2" >&2; exit 1; }
}
link_source "$dep" src/abb_libegm
for pkg in yumi_description yumi_egm_hw yumi_control; do link_source "$repo/$pkg" "src/yumi/$pkg"; done
sha256sum --quiet -c verified.sha256
