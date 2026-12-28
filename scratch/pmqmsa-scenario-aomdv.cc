/*
 * pmqmsa-scenario-aomdv.cc -- FANET scenario for the aomdv routing module (ns-2.35 AOMDV port,
 * node-disjoint, MaxPaths 3, PrimAltPathLenDiff 1). Control overhead = every IPv4
 * transmission of an AOMDV packet (UDP 654), counted exactly like AODV.
 *
 * Audit (V3): with the environment variable AOMDV_AUDIT=<period s> set, every node's routing
 * table is inspected periodically after the warm-up and a "# AOMDV-AUDIT" line is printed at
 * the end. Without the variable the scenario is unchanged (no extra events).
 */
#include "ns3/aomdv-module.h"
#include "ns3/ipv4-list-routing.h"

#include "pmqmsa-core.h"
#include "pmqmsa-aomdv-presets.h"

#include <cstdlib>
#include <set>

static std::unique_ptr<Ipv4RoutingHelper>
MakeRouting(const std::string& proto, const AttrList& attrs)
{
    PmqmsaAomdvAttrs pre;
    if (!PmqmsaAomdvPreset(proto, pre))
        NS_FATAL_ERROR("Unknown protocol: " << proto);
    AttrList all(pre.begin(), pre.end());
    all.insert(all.end(), attrs.begin(), attrs.end()); // user attributes last
    return Make<AomdvHelper>(all);
}

namespace
{
struct Audit
{
    double period = 0;
    uint64_t snapshots = 0;
    uint64_t routes = 0;           // VALID (node, dst) routes seen
    uint64_t multi = 0;            // routes with >= 2 paths
    uint64_t paths = 0;            // total paths
    uint64_t overMax = 0;          // routes with more than MaxPaths paths
    uint64_t dupNextHop = 0;       // two paths share a next hop
    uint64_t dupLastHop = 0;       // two paths share a last hop (node-disjointness)
    uint64_t hopSpread = 0;        // max-min hop count > PrimAltPathLenDiff
    uint64_t pathChecks = 0;       // (u -> v) path checks with v holding a VALID route
    uint64_t seqNewer = 0;         // seq_v > seq_u (ok)
    uint64_t advOk = 0;            // seq equal and adv_u > adv_v (ok)
    uint64_t advUnset = 0;         // seq equal, u has not advertised (ok, u not used by others)
    uint64_t violations = 0;       // seq_v < seq_u, or seq equal and adv_u <= adv_v
    uint64_t dangling = 0;         // next hop has no VALID route to dst
    uint64_t headWalks = 0;        // head-path walks
    uint64_t headLoops = 0;        // head-path walks that revisit a node
    uint64_t headReached = 0;      // head-path walks that reach the destination
} g_audit;

Ptr<aomdv::RoutingProtocol>
GetAomdv(Ptr<Node> n)
{
    Ptr<Ipv4> ipv4 = n->GetObject<Ipv4>();
    Ptr<Ipv4RoutingProtocol> rp = ipv4->GetRoutingProtocol();
    if (auto a = DynamicCast<aomdv::RoutingProtocol>(rp))
        return a;
    if (auto l = DynamicCast<Ipv4ListRouting>(rp))
    {
        int16_t prio;
        for (uint32_t i = 0; i < l->GetNRoutingProtocols(); ++i)
            if (auto a = DynamicCast<aomdv::RoutingProtocol>(l->GetRoutingProtocol(i, prio)))
                return a;
    }
    return nullptr;
}

void
AuditOnce()
{
    using RS = aomdv::RoutingProtocol::RouteSnapshot;
    uint32_t n = NodeList::GetNNodes();
    std::map<Ipv4Address, uint32_t> idx;
    std::vector<std::map<Ipv4Address, RS>> tab(n);
    uint32_t maxPaths = 3, lenDiff = 1;
    for (uint32_t i = 0; i < n; ++i)
    {
        Ptr<Node> node = NodeList::GetNode(i);
        Ptr<Ipv4> ipv4 = node->GetObject<Ipv4>();
        if (!ipv4)
            continue;
        for (uint32_t k = 1; k < ipv4->GetNInterfaces(); ++k)
            idx[ipv4->GetAddress(k, 0).GetLocal()] = i;
        auto a = GetAomdv(node);
        if (!a)
            continue;
        UintegerValue v;
        a->GetAttribute("MaxPaths", v);
        maxPaths = v.Get();
        a->GetAttribute("PrimAltPathLenDiff", v);
        lenDiff = v.Get();
        for (auto& r : a->GetValidRoutes())
            tab[i][r.dst] = r;
    }
    g_audit.snapshots++;
    for (uint32_t u = 0; u < n; ++u)
    {
        for (auto& [d, r] : tab[u])
        {
            g_audit.routes++;
            g_audit.paths += r.paths.size();
            if (r.paths.size() >= 2)
                g_audit.multi++;
            if (r.paths.size() > maxPaths)
                g_audit.overMax++;
            std::set<Ipv4Address> nh, lh;
            uint16_t mn = 0xffff, mx = 0;
            for (auto& p : r.paths)
            {
                if (!nh.insert(p.nextHop).second)
                    g_audit.dupNextHop++;
                if (!lh.insert(p.lastHop).second)
                    g_audit.dupLastHop++;
                mn = std::min(mn, p.hopCount);
                mx = std::max(mx, p.hopCount);
            }
            if (!r.paths.empty() && uint32_t(mx - mn) > lenDiff)
                g_audit.hopSpread++;
            // advertised-hop-count condition on every path u -> v
            for (auto& p : r.paths)
            {
                if (p.nextHop == d)
                    continue;
                auto it = idx.find(p.nextHop);
                if (it == idx.end())
                    continue;
                auto jt = tab[it->second].find(d);
                if (jt == tab[it->second].end())
                {
                    g_audit.dangling++;
                    continue;
                }
                const RS& rv = jt->second;
                g_audit.pathChecks++;
                if (rv.seqNo > r.seqNo)
                    g_audit.seqNewer++;
                else if (r.advHops != aomdv::AOMDV_INFINITY && rv.seqNo == r.seqNo && r.advHops > rv.advHops)
                    g_audit.advOk++;
                else if (rv.seqNo == r.seqNo && r.advHops == aomdv::AOMDV_INFINITY)
                    g_audit.advUnset++;
                else
                {
                    g_audit.violations++;
                    if (std::getenv("AOMDV_AUDIT_VERBOSE"))
                    {
                        std::cout << "# VIOL t=" << Simulator::Now().GetSeconds() << " u=" << u << " dst=" << d
                                  << " u.seq=" << r.seqNo << " u.adv=" << r.advHops << " via v=" << it->second
                                  << " v.seq=" << rv.seqNo << " v.adv=" << rv.advHops << " u.paths:";
                        for (auto& q : r.paths)
                            std::cout << " [" << q.nextHop << "," << q.lastHop << "," << q.hopCount << "]";
                        std::cout << " v.paths:";
                        for (auto& q : rv.paths)
                            std::cout << " [" << q.nextHop << "," << q.lastHop << "," << q.hopCount << "]";
                        std::cout << std::endl;
                    }
                }
            }
            // head-path walk (the path data actually follows)
            g_audit.headWalks++;
            std::set<uint32_t> seen{u};
            uint32_t cur = u;
            for (int step = 0; step < 64; ++step)
            {
                auto ct = tab[cur].find(d);
                if (ct == tab[cur].end() || ct->second.paths.empty())
                    break; // dangling
                Ipv4Address nx = ct->second.paths.front().nextHop;
                if (nx == d)
                {
                    g_audit.headReached++;
                    break;
                }
                auto it = idx.find(nx);
                if (it == idx.end())
                    break;
                if (!seen.insert(it->second).second)
                {
                    g_audit.headLoops++;
                    break;
                }
                cur = it->second;
            }
        }
    }
    Simulator::Schedule(Seconds(g_audit.period), &AuditOnce);
}
} // namespace

int
main(int argc, char* argv[])
{
    if (const char* e = std::getenv("AOMDV_AUDIT"))
    {
        g_audit.period = std::atof(e);
        if (g_audit.period > 0)
            Simulator::Schedule(Seconds(60.0 + g_audit.period / 2), &AuditOnce);
    }
    // AOMDV_E4=1 collects the MAC outcome by hop count and path age, and the fate of
    // alternate paths (used before removal or not)
    aomdv::RoutingProtocol::s_e4On = std::getenv("AOMDV_E4") != nullptr;
    int rc = FanetMain(argc, argv, "AOMDV", &MakeRouting);
    {
        using RP = aomdv::RoutingProtocol;
        std::cout << "# AQSTAT sel=" << RP::s_selTotal << " nonHead=" << RP::s_selNonHead << " qUpd=" << RP::s_qUpd
                  << " explore=" << RP::s_qExplore << " epsMean=" << (RP::s_tickN ? RP::s_epsTickSum / RP::s_tickN : 0.0)
                  << " alphaMean=" << (RP::s_tickN ? RP::s_alphaTickSum / RP::s_tickN : 0.0) << std::endl;
    }
    if (aomdv::RoutingProtocol::s_e4On)
    {
        for (const auto& [k, v] : aomdv::RoutingProtocol::s_e4Bins)
            std::cout << "# E4 hop=" << k.first << " ageBin=" << k.second << " ack=" << v.first
                      << " drop=" << v.second << std::endl;
        // spread of the ACK ratio between routes with the same hop count (routes with >= 10
        // data frames): per hop count, number of routes and a histogram in 5 % bins
        std::map<uint32_t, std::vector<uint32_t>> spread;
        for (const auto& [k, r] : aomdv::RoutingProtocol::s_e4Rec)
            if (r.ack + r.drop >= 10)
            {
                auto& h = spread[r.hop];
                h.resize(21, 0);
                h[uint32_t(20.0 * r.ack / (r.ack + r.drop))]++;
            }
        for (const auto& [hop, h] : spread)
        {
            std::cout << "# E4SPREAD hop=" << hop << " bins5pct=";
            for (uint32_t i = 0; i < h.size(); ++i)
                std::cout << (i ? "," : "") << h[i];
            std::cout << std::endl;
        }
        std::cout << "# AOMDV-ALT inserted=" << aomdv::AomdvAltStats::inserted
                  << " removedUsed=" << aomdv::AomdvAltStats::removedUsed
                  << " removedUnused=" << aomdv::AomdvAltStats::removedUnused << std::endl;
    }
    if (g_audit.period > 0)
    {
        auto& c = aomdv::RoutingProtocol::GetCounters();
        auto& a = g_audit;
        std::cout << "# AOMDV-AUDIT snapshots=" << a.snapshots << " routes=" << a.routes
                  << " pathsPerRoute=" << (a.routes ? double(a.paths) / a.routes : 0)
                  << " multiPct=" << (a.routes ? 100.0 * a.multi / a.routes : 0)
                  << " overMax=" << a.overMax << " dupNextHop=" << a.dupNextHop
                  << " dupLastHop=" << a.dupLastHop << " hopSpread=" << a.hopSpread
                  << " pathChecks=" << a.pathChecks << " seqNewer=" << a.seqNewer
                  << " advOk=" << a.advOk << " advUnset=" << a.advUnset
                  << " violations=" << a.violations << " dangling=" << a.dangling
                  << " headWalks=" << a.headWalks << " headReached=" << a.headReached
                  << " headLoops=" << a.headLoops
                  << " altInserted=" << c.altPathsInserted
                  << " lossWithBackup=" << c.pathLossesWithBackup
                  << " lossAllPaths=" << c.routeDownAllPaths << std::endl;
    }
    return rc;
}
