#!/usr/bin/env bash
# build.sh -- link modules/scratch, reconfigure, rebuild ns-3.48 and run one smoke simulation.
#   JOBS=8 bash ~/qmaodv-ns348/tools/build.sh
set -euo pipefail
source "$(dirname "$(readlink -f "$0")")/env.sh"
JOBS=${JOBS:-$(nproc)}
[ -d "$PMQMSA_NS3/src" ] || { echo "no ns-3 tree at $PMQMSA_NS3: run tools/tools/setup-ns3.sh first"; exit 1; }
echo "repo: $(git -C "$PMQMSA_REPO" log --oneline -1)"
bash "$PMQMSA_REPO/tools/sync.sh" >/dev/null
MODS="$PMQMSA_BASE_MODULES"
for m in "$PMQMSA_REPO"/src/*/; do MODS="$MODS;$(basename "$m")"; done
cd "$PMQMSA_NS3"
./ns3 configure --build-profile=optimized --disable-examples --disable-tests --enable-modules="$MODS" >/dev/null
nice -n 19 ./ns3 build -j "$JOBS"
echo "== smoke run (expected: QMAODV,20,20,4,401,13600,3002,22.0735,...)"
FANET_DIAG=1 ./build/scratch/ns3.48-pmqmsa-scenario-aomdv-optimized --protocol=QMAODV --run=401 \
  --mobility=gm --area=1000 --zMin=80 --zMax=120 --vmin=5 --vmax=20 --rate=4 --simTime=200 --warmup=30 \
  --bsPos=center --nUav=20 --channel=fading --nakagamiM=10 --txPowerDbm=-1.9 | grep -E "^# AQSTAT|^QMAODV,"
