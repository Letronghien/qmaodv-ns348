# env.sh -- paths used by the tools of this repository (sourced by the other *.sh tools).
# Override any of them by exporting the variable before calling a tool.
PMQMSA_REPO=${PMQMSA_REPO:-$HOME/qmaodv-ns348}             # git clone of this repository
PMQMSA_HOME=${PMQMSA_HOME:-$HOME/qmaodv-work}            # work area: ns-3 tree + results (never in git)
PMQMSA_NS3=${PMQMSA_NS3:-$PMQMSA_HOME/ns-3.48}           # isolated ns-3.48 tree (own build/ and CMake cache)
PMQMSA_RESULTS=${PMQMSA_RESULTS:-$PMQMSA_HOME/results}
NS3_TAG=${NS3_TAG:-ns-3.48}
# upstream modules the scenarios need; every module under $PMQMSA_REPO/src is added automatically
PMQMSA_BASE_MODULES=${PMQMSA_BASE_MODULES:-"aodv;dsdv;dsr;applications;energy;flow-monitor;internet;mobility;network;propagation;wifi"}
