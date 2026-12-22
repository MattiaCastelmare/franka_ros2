#!/bin/bash

# Clone Franka dependencies into the workspace (libfranka, franka_description)
vcs import /ros2_ws/src < /ros2_ws/src/franka.repos --recursive --skip-existing

# --skip-existing never moves a checkout that is already there, so a version
# bump in franka.repos (e.g. libfranka 0.15.0 -> 0.20.4 for FR3 firmware 5.9+,
# 21/12/2026) would be silently ignored on a machine that cloned the old one.
# Bring each clean checkout to the version franka.repos asks for; a checkout
# with local changes is left alone with a warning. No network: warn, go on.
align_repo() {
  local name=$1 want=$2 dir=/ros2_ws/src/$1 have
  [ -d "$dir/.git" ] && [ -n "$want" ] || return 0
  have=$(git -C "$dir" describe --tags --exact-match 2>/dev/null)
  [ "$have" = "$want" ] && return 0
  if [ -n "$(git -C "$dir" status --porcelain --untracked-files=no 2>/dev/null)" ]; then
    echo "[franka_entrypoint] WARNING: $name has local changes, left at '${have:-?}' (franka.repos wants $want)"
    return 0
  fi
  echo "[franka_entrypoint] $name '${have:-?}' -> $want (franka.repos): rebuild it with colcon"
  if git -C "$dir" fetch -q --tags origin \
     && git -C "$dir" -c advice.detachedHead=false checkout -q "$want" \
     && git -C "$dir" submodule update -q --init --recursive; then
    return 0
  fi
  echo "[franka_entrypoint] WARNING: could not move $name to $want (network?), still at '${have:-?}'"
}

while read -r name want; do
  align_repo "$name" "$want"
done < <(awk '/^  [A-Za-z0-9_]+:$/ {n=$1; sub(":", "", n)} /^    version:/ {print n, $2}' /ros2_ws/src/franka.repos)

exec "$@"
