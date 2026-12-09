#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
# Prepare data/bags (gitignored), the host path mounted read-only at /data/bags by the
# devcontainer (initializeCommand) and by scripts/dc. Bags are optional:
#   STRIDE_BAGS_DIR set   -> data/bags links to it
#   an existing link      -> kept
#   otherwise             -> data/bags is an empty directory
# A non-empty real data/bags directory (bags copied in by hand) is left alone.
# Idempotent; host side only (no-op inside the container).
set -euo pipefail
[[ -f /.dockerenv ]] && exit 0
ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
link="$ws/data/bags"
mkdir -p "$ws/data"

src="${STRIDE_BAGS_DIR:-}"

# an empty real dir is our own earlier fallback: replace it if a source has appeared since
[[ -n "$src" && -d "$link" && ! -L "$link" ]] && rmdir "$link" 2>/dev/null || true
if [[ -d "$link" && ! -L "$link" ]]; then
  echo "bags_link: /data/bags <- $link (local directory, unchanged)"
elif [[ -n "$src" ]]; then
  if [[ ! -d "$src" ]]; then
    echo "bags_link: STRIDE_BAGS_DIR=$src is not a directory" >&2
    exit 1
  fi
  src="$(cd "$src" && pwd)"
  [[ "$src" == "$link" ]] || ln -sfn "$src" "$link"
  echo "bags_link: /data/bags <- $src"
elif [[ -L "$link" && -d "$link" ]]; then
  echo "bags_link: /data/bags <- $(readlink "$link") (existing link, unchanged)"
else
  [[ -L "$link" ]] && rm -f "$link"
  mkdir -p "$link"
  echo "bags_link: no bags found; /data/bags is empty (set STRIDE_BAGS_DIR or copy bags into data/bags)"
fi
