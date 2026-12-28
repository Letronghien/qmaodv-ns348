/*
 * pmqmsa-aomdv-presets.h -- protocols on the common multipath core (aomdv module: route discovery and
 * maintenance of the ns-2.35 AOMDV port). They differ only in how a data packet chooses its next hop among
 * the valid paths (attribute PathSelection).
 *
 *   AOMDV       Head: always the head path (ns-2.35)
 *   PMAODV      Probabilistic: p ~ 1/hop count at every node, every packet          (PMAODV-k: MaxPaths = k)
 *   QMAODV      QLearning: epsilon-greedy on Q(dst, next hop), MAC ACK + one-hop delay reward
 *
 * Variants (frozen Q, gamma = 0, parameter changes) are passed with --routingAttrs by tools/run_experiments.py.
 */
#ifndef PMQMSA_AOMDV_PRESETS_H
#define PMQMSA_AOMDV_PRESETS_H

#include <string>
#include <utility>
#include <vector>

using PmqmsaAomdvAttrs = std::vector<std::pair<std::string, std::string>>;

/// @return true and the attributes if proto names a protocol of the chain on the common core
static bool
PmqmsaAomdvPreset(const std::string& proto, PmqmsaAomdvAttrs& out)
{
    out.clear();
    if (proto == "AOMDV")
        return true;
    if (proto == "PMAODV")
    {
        out = {{"PathSelection", "Probabilistic"}};
        return true;
    }
    if (proto.rfind("PMAODV-", 0) == 0 && proto.size() > 7)
    {
        out = {{"PathSelection", "Probabilistic"}, {"MaxPaths", proto.substr(7)}};
        return true;
    }
    if (proto == "QMAODV")
    {
        out = {{"PathSelection", "QLearning"}};
        return true;
    }
    return false;
}

#endif
