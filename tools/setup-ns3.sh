#!/usr/bin/env bash
# setup-ns3.sh -- step 0: create the isolated ns-3.48 tree used by this repository.
#
#   bash ~/qmaodv-ns348/tools/setup-ns3.sh          # clone, patch, link, configure, build
#   JOBS=8 bash ~/qmaodv-ns348/tools/setup-ns3.sh   # default JOBS = nproc
#   SKIP_BUILD=1 bash ...                               # stop after configure
#
# Fresh upstream ns-3.48 + ns3-patches/. Writes only inside $PMQMSA_HOME.
set -euo pipefail
source "$(dirname "$(readlink -f "$0")")/env.sh"
JOBS=${JOBS:-$(nproc)}
[ -e "$PMQMSA_NS3" ] && { echo "$PMQMSA_NS3 already exists; remove it first if you really want a new tree"; exit 1; }
mkdir -p "$PMQMSA_HOME" "$PMQMSA_RESULTS"

echo "== clone $NS3_TAG"
git clone -q --depth 1 --branch "$NS3_TAG" https://gitlab.com/nsnam/ns-3-dev.git "$PMQMSA_NS3" 2>/dev/null \
  || git clone -q --depth 1 --branch "$NS3_TAG" https://github.com/nsnam/ns-3-dev-git.git "$PMQMSA_NS3"
echo "ns-3 commit: $(git -C "$PMQMSA_NS3" rev-parse HEAD)" | tee "$PMQMSA_HOME/ns3-commit.txt"

echo "== apply ns3-patches"
for p in "$PMQMSA_REPO"/ns3-patches/*.patch; do
  git -C "$PMQMSA_NS3" apply --check "$p" && git -C "$PMQMSA_NS3" apply "$p" && echo "applied $(basename "$p")"
done

echo "== link repo modules and scratch files"
bash "$PMQMSA_REPO/tools/sync.sh"

MODS="$PMQMSA_BASE_MODULES"
for m in "$PMQMSA_REPO"/src/*/; do MODS="$MODS;$(basename "$m")"; done
echo "== configure (optimized) modules: $MODS"
cd "$PMQMSA_NS3"
./ns3 configure --build-profile=optimized --disable-examples --disable-tests --enable-modules="$MODS"
[ "${SKIP_BUILD:-0}" = 1 ] && { echo "SKIP_BUILD=1: stopping after configure"; exit 0; }

echo "== build (-j $JOBS, nice 19)"
nice -n 19 ./ns3 build -j "$JOBS"
echo "== binaries"; ls build/scratch/ | grep -- '-optimized$' || true
echo "done. Next: bash $PMQMSA_REPO/tools/build.sh (smoke run)"
