#!/usr/bin/env bash
# sync.sh -- link the repo's modules and scratch files into the isolated ns-3 tree.
# Symlinks: what is pulled from GitHub into $PMQMSA_REPO is exactly what gets compiled.
# Idempotent; run again after a pull that adds a module or an pmqmsa-* scratch file.
set -euo pipefail
source "$(dirname "$(readlink -f "$0")")/env.sh"
[ -d "$PMQMSA_NS3/src" ] || { echo "no ns-3 tree at $PMQMSA_NS3 (run tools/setup-ns3.sh)"; exit 1; }
for m in "$PMQMSA_REPO"/src/*/; do
  m=${m%/}; name=$(basename "$m"); dst="$PMQMSA_NS3/src/$name"
  if [ -e "$dst" ] && [ ! -L "$dst" ]; then echo "refusing: $dst exists and is not a symlink"; exit 1; fi
  ln -sfn "$m" "$dst"; echo "module  $name -> $m"
done
for f in "$PMQMSA_REPO"/scratch/pmqmsa-*; do
  dst="$PMQMSA_NS3/scratch/$(basename "$f")"
  if [ -e "$dst" ] && [ ! -L "$dst" ]; then echo "refusing: $dst exists and is not a symlink"; exit 1; fi
  ln -sfn "$f" "$dst"; echo "scratch $(basename "$f")"
done
for l in "$PMQMSA_NS3"/scratch/pmqmsa-* "$PMQMSA_NS3"/src/*; do
  [ -L "$l" ] && [ ! -e "$l" ] && { rm "$l"; echo "removed stale link $l"; }
done
true
