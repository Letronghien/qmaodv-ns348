/*
 * pmqmsa-core.h -- common body of every pmqmsa-scenario-<module>.cc.
 * A scenario file only includes its routing module, defines MakeRouting() and calls FanetMain().
 *
 * Output (stdout):
 *   "# METRICS k=v ..."  extra metrics (always; before the CSV line)
 *   CSV (14 fields): protocol,nUav,vmax,rate,run,tx,rx,pdr,delay_ms,thr_kbps,ctrl,nrl,
 *                               depleted,firstDepletion
 * With --warmup=W > 0 every traffic metric (CSV and METRICS) covers [W, simTime] only.
 * --topology=lots (UAV teams, experiment E4) and --topology=chain (lattice, experiment E5) add # AGRI / # PATH lines;
 * the default --topology=free leaves every earlier scenario unchanged.
 */
#ifndef PMQMSA_CORE_H
#define PMQMSA_CORE_H

#include "pmqmsa-channel.h"

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/energy-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/traffic-control-module.h"
#include "ns3/wifi-module.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <type_traits>
#include <utility>
#include <vector>

using namespace ns3;

// ---------- routing-control counter: every IPv4 transmission of an AODV-family packet (UDP 654)
static uint64_t g_ctrlTx = 0;
static uint64_t g_ctrlByType[5] = {0, 0, 0, 0, 0}; // [1]=RREQ [2]=RREP/HELLO [3]=RERR [4]=RREP-ACK
static const uint16_t AODV_PORT = 654;
static const uint16_t DSDV_PORT = 269; // DSDV control traffic (ns-3 dsdv module)

// standard metrics, printed on a separate "# STD" line
static uint64_t g_dataTx = 0;      // every IPv4 transmission of a data packet (UDP 9)
static uint64_t g_dataFwd = 0;     // ... of which by a node that is not the packet's source
static uint64_t g_ctrlBytes = 0;   // IPv4 bytes of routing-control transmissions
static const uint16_t DATA_PORT = 9;
static const uint8_t DSR_PROTO = 48; // ns-3 DSR (IP protocol 48)

// ---------- AGRI (--topology=lots): agricultural teams of UAVs, one team per lot; members send to the
// team leader (port 9), the leader relays every packet to the base station (port 11, --uplink=fanet) or
// has an out-of-band uplink that is not simulated (--uplink=oob). Unused (all zero) by default.
static const uint16_t UPLINK_PORT = 11;
static uint64_t g_upTx = 0, g_upFwd = 0, g_warmUpTx = 0, g_warmUpFwd = 0; // IPv4 transmissions of port 11
static double g_agWarmup = 0.0;
static uint32_t g_agPerLot = 0;
static std::map<uint32_t, uint32_t> g_agUavOfAddr;          // IPv4 address -> UAV index
static std::set<std::pair<uint32_t, uint32_t>> g_agRx1Seen; // (source UAV, seq) received by its leader
static std::vector<uint64_t> g_agRx1Lot, g_agTx2Lot, g_agRx2Lot; // per lot, sent at t >= warm-up
static uint64_t g_agRx1 = 0, g_agTx2 = 0, g_agRx2 = 0, g_agRelayAll = 0;
static double g_agD1Sum = 0.0, g_agDeSum = 0.0, g_agD2Sum = 0.0;
static std::map<uint32_t, uint64_t> g_agD1Hist, g_agDeHist;    // 1-ms bins
static std::set<uint64_t> g_agRx2Seen;
static std::vector<Ptr<Socket>> g_agUpSock;                   // per lot (leader) uplink socket
static uint32_t g_agPktSize = 512;
static double g_agLotMaxOut = 0.0, g_agLeaderMaxDrift = 0.0;  // --mobCheck
static uint64_t g_agLotN = 0;

// ---------- PATH (review 2, --topology=lots|chain only): hop count of the delivered copies of data packets
// (65 - TTL at the receiver, TTL 64 at the source), PHY transmission starts of data frames (every MAC
// attempt, retries included) and TTL-expired drops; port 9 (tier 1 / chain flows) and port 11 (tier 2).
static bool g_pathOn = false;
static double g_pathWarmup = 0.0;
static std::map<uint32_t, uint64_t> g_pathHop1, g_pathHop2;
static uint64_t g_phyData1 = 0, g_phyData2 = 0, g_warmPhyData1 = 0, g_warmPhyData2 = 0;
static uint64_t g_ttlDrop1 = 0, g_ttlDrop2 = 0, g_warmTtlDrop1 = 0, g_warmTtlDrop2 = 0;

static int
PathPort(Ptr<Packet> c) // UDP destination port of a packet that starts with the UDP header, else -1
{
    UdpHeader udp;
    if (c->GetSize() < 8 || c->RemoveHeader(udp) == 0)
        return -1;
    return udp.GetDestinationPort();
}

static void
PathLocalDeliver(const Ipv4Header& ip, Ptr<const Packet> p, uint32_t)
{
    if (ip.GetProtocol() != 17 || Simulator::Now().GetSeconds() < g_pathWarmup)
        return;
    int port = PathPort(p->Copy());
    uint32_t hops = 65u - std::min<uint32_t>(64u, ip.GetTtl());
    if (port == 9)
        g_pathHop1[hops]++;
    else if (port == 11)
        g_pathHop2[hops]++;
}

static void
PathDrop(const Ipv4Header& ip, Ptr<const Packet> p, Ipv4L3Protocol::DropReason r, Ptr<Ipv4>, uint32_t)
{
    if (r != Ipv4L3Protocol::DROP_TTL_EXPIRED || ip.GetProtocol() != 17)
        return;
    int port = PathPort(p->Copy());
    if (port == 9)
        g_ttlDrop1++;
    else if (port == 11)
        g_ttlDrop2++;
}

static void
PathPhyTxBegin(Ptr<const Packet> p, double)
{
    Ptr<Packet> c = p->Copy();
    WifiMacHeader mh;
    if (c->RemoveHeader(mh) == 0 || !mh.IsData())
        return;
    LlcSnapHeader llc;
    if (c->RemoveHeader(llc) == 0 || llc.GetType() != 0x0800)
        return;
    Ipv4Header ip;
    if (c->RemoveHeader(ip) == 0 || ip.GetProtocol() != 17)
        return;
    int port = PathPort(c);
    if (port == 9)
        g_phyData1++;
    else if (port == 11)
        g_phyData2++;
}

static std::string
PathHist(const std::map<uint32_t, uint64_t>& h, double& mean, uint64_t& n)
{
    std::ostringstream o;
    double s = 0.0;
    n = 0;
    for (const auto& [k, v] : h)
    {
        o << (n ? "," : "") << k << ":" << v;
        s += double(k) * v;
        n += v;
    }
    if (h.empty())
        o << "-";
    mean = n ? s / n : 0.0;
    return o.str();
}

// ---------- application-level traffic metrics (UdpServer side). Used for the CSV line only
// when g_appMetrics is set (DSR: packets travel as IP protocol 48 and FlowMonitor cannot
// classify them); always reported on the # STD line as a cross-check of FlowMonitor.
static bool g_appMetrics = false;
static double g_appWarmup = 0.0;
static uint64_t g_appRx = 0, g_appRxBytes = 0;
static double g_appDelaySum = 0.0;
static std::map<uint32_t, uint64_t> g_appDelayHist; // 1-ms bin -> packets

static std::set<std::pair<uint32_t, uint32_t>> g_appRxUnique; // (source, seq) received after warm-up
static uint64_t g_appRxDup = 0;                                // duplicate receptions (not counted)
// application-level counters of the priority class (port 10), used for DSR (FlowMonitor-blind)
static std::set<std::pair<uint32_t, uint32_t>> g_prioRxUnique;
static uint64_t g_prioRx = 0;
static double g_prioDelaySum = 0.0;
static std::map<uint32_t, uint64_t> g_prioDelayHist;
static std::vector<Ptr<UdpClient>> g_prioClients;
static std::vector<uint64_t> g_prioTxAtWarmup;

static void
PrioRxTrace(Ptr<const Packet> p, const Address& from, const Address&)
{
    if (Simulator::Now().GetSeconds() < g_appWarmup || p->GetSize() == 0)
        return;
    SeqTsHeader st;
    p->PeekHeader(st);
    if (!g_prioRxUnique
             .insert({InetSocketAddress::IsMatchingType(from) ? InetSocketAddress::ConvertFrom(from).GetIpv4().Get() : 0u,
                      st.GetSeq()})
             .second)
        return;
    double d = (Simulator::Now() - st.GetTs()).GetSeconds();
    g_prioRx++;
    g_prioDelaySum += d;
    g_prioDelayHist[uint32_t(d * 1000.0)]++;
}

static void
AppRxTrace(Ptr<const Packet> p, const Address& from, const Address&)
{
    if (Simulator::Now().GetSeconds() < g_appWarmup || p->GetSize() == 0)
        return;
    SeqTsHeader st;
    p->PeekHeader(st);
    double d = (Simulator::Now() - st.GetTs()).GetSeconds();
    // count each (source, sequence number) once; DSR can deliver a packet twice (salvaging)
    if (!g_appRxUnique
             .insert({InetSocketAddress::IsMatchingType(from) ? InetSocketAddress::ConvertFrom(from).GetIpv4().Get() : 0u,
                      st.GetSeq()})
             .second)
    {
        g_appRxDup++;
        return;
    }
    g_appRx++;
    g_appRxBytes += p->GetSize();
    g_appDelaySum += d;
    g_appDelayHist[uint32_t(d * 1000.0)]++;
}

// optional hook run after the internet stack is installed (DSR is installed this way;
// the routing factory then returns nullptr)
static std::function<void(NodeContainer&)> g_postStackInstall;

static void
Ipv4TxTrace(Ptr<const Packet> p, Ptr<Ipv4> ipv4, uint32_t)
{
    Ptr<Packet> c = p->Copy();
    Ipv4Header ip;
    if (c->RemoveHeader(ip) == 0)
        return;
    if (ip.GetProtocol() == DSR_PROTO)
    {
        // DSR fixed-size header: [0] next header, [1] message type (1 control, 2 data),
        // [2..3] source node id (little endian, ns-3 Buffer::WriteU16)
        uint8_t b[4] = {0, 0, 0, 0};
        if (c->CopyData(b, 4) < 4)
            return;
        if (b[1] == 1)
        {
            g_ctrlBytes += p->GetSize();
            g_ctrlTx++;
        }
        else if (b[1] == 2)
        {
            g_dataTx++;
            uint16_t srcId = uint16_t(b[2]) | (uint16_t(b[3]) << 8);
            if (ipv4 && ipv4->GetObject<Node>()->GetId() != srcId)
                g_dataFwd++;
        }
        return;
    }
    if (ip.GetProtocol() != UdpL4Protocol::PROT_NUMBER)
        return;
    UdpHeader udp;
    c->RemoveHeader(udp);
    if (udp.GetDestinationPort() == DATA_PORT)
    {
        g_dataTx++;
        if (ipv4 && ipv4->GetInterfaceForAddress(ip.GetSource()) < 0)
            g_dataFwd++;
        return;
    }
    if (udp.GetDestinationPort() == UPLINK_PORT) // AGRI: leader -> base station relay
    {
        g_upTx++;
        if (ipv4 && ipv4->GetInterfaceForAddress(ip.GetSource()) < 0)
            g_upFwd++;
        return;
    }
    if (udp.GetDestinationPort() == AODV_PORT || udp.GetSourcePort() == AODV_PORT)
    {
        g_ctrlBytes += p->GetSize();
        g_ctrlTx++;
        uint8_t type = 0; // first byte = AODV TypeHeader
        if (c->GetSize() >= 1)
            c->CopyData(&type, 1);
        if (type >= 1 && type <= 4)
            g_ctrlByType[type]++;
    }
    else if (udp.GetDestinationPort() == DSDV_PORT || udp.GetSourcePort() == DSDV_PORT)
    {
        g_ctrlBytes += p->GetSize();
        g_ctrlTx++; // DSDV periodic/triggered updates
    }
}

// ---------- routing attributes: "Name=Value;Name2=Value2" -> helper.Set(Name, StringValue(Value))
using AttrList = std::vector<std::pair<std::string, std::string>>;

static AttrList
ParseAttrs(const std::string& s)
{
    AttrList out;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, ';'))
    {
        auto eq = item.find('=');
        if (eq != std::string::npos && eq > 0)
            out.emplace_back(item.substr(0, eq), item.substr(eq + 1));
    }
    return out;
}

// random streams of the routing protocol, set by Make<H>() when the helper can assign them
static std::function<int64_t(NodeContainer, int64_t)> g_routingStreams;

template <class H, class = void>
struct HasAssignStreams : std::false_type
{
};

template <class H>
struct HasAssignStreams<
    H,
    std::void_t<decltype(std::declval<H&>().AssignStreams(std::declval<NodeContainer>(), int64_t()))>>
    : std::true_type
{
};

template <class H>
static std::unique_ptr<Ipv4RoutingHelper>
Make(const AttrList& attrs)
{
    auto h = std::make_unique<H>();
    for (const auto& kv : attrs)
        h->Set(kv.first, StringValue(kv.second));
    if constexpr (HasAssignStreams<H>::value)
    {
        H* p = h.get();
        g_routingStreams = [p](NodeContainer c, int64_t s) { return p->AssignStreams(c, s); };
    }
    return h;
}

using RoutingFactory = std::function<std::unique_ptr<Ipv4RoutingHelper>(const std::string&, const AttrList&)>;

// ---------- per-UAV application counters (packets generated after a UAV died)
static std::vector<Ptr<UdpClient>> g_clients;
static std::vector<uint64_t> g_txBytesAtDeath;   // UdpClient::GetTotalTx() when the UAV died
static std::vector<uint64_t> g_txBytesAtWarmup;  // ... at the end of the warm-up
// ---------- energy bookkeeping (UAV counted as depleted at the BasicEnergySource
// low-battery threshold, where the WifiRadioEnergyModel switches the PHY off)
static std::vector<Ptr<energy::BasicEnergySource>> g_sources;
static std::vector<bool> g_depleted;
static uint32_t g_nDepleted = 0;
static double g_firstDepletion = -1.0;
static double g_lowThreshold = 0.10;
static double g_sumFracAtDeath = 0.0; // battery fraction when each UAV died
static std::vector<bool> g_phyOffDone;  // PHY actually switched off

// the energy source must not call WifiPhy::SetOffMode() directly: in ns-3.48 this can
// happen in the middle of a reception, and the pending reception event then aborts with
// "Invalid WifiPhy state OFF". PollEnergy() switches the PHY off safely instead.
static void
NoOpDepletion()
{
}
// ---------- energy diagnostics (--energyDebug=1)
static energy::DeviceEnergyModelContainer g_models;
static NetDeviceContainer g_uavDev;

static void
EnergyReport()
{
    double t = Simulator::Now().GetSeconds();
    double sumFrac = 0.0, sumRadio = 0.0;
    uint32_t nOff = 0;
    for (uint32_t i = 0; i < g_models.GetN(); ++i)
    {
        Ptr<energy::BasicEnergySource> src = g_sources[i];
        Ptr<WifiRadioEnergyModel> m = DynamicCast<WifiRadioEnergyModel>(g_models.Get(i));
        Ptr<WifiNetDevice> wd = DynamicCast<WifiNetDevice>(g_uavDev.Get(i));
        double remain = src->GetRemainingEnergy();
        double radioJ = m ? m->GetTotalEnergyConsumption() : -1.0;
        bool off = wd && wd->GetPhy() && wd->GetPhy()->IsStateOff();
        sumFrac += remain / src->GetInitialEnergy();
        sumRadio += radioJ;
        nOff += off ? 1 : 0;
        if (i < 3)
        {
            std::cout << "# ENERGY t=" << t << " uav=" << i << " init=" << src->GetInitialEnergy()
                      << " remainJ=" << remain << " radioJ=" << radioJ
                      << " currentA=" << (m ? m->GetCurrentA() : -1.0)
                      << " state=" << (m ? static_cast<int>(m->GetCurrentState()) : -1)
                      << " phyOff=" << off << std::endl;
        }
    }
    std::cout << "# ENERGY t=" << t << " ALL avgRemainFrac=" << sumFrac / g_models.GetN()
              << " totalRadioJ=" << sumRadio << " phyOffCount=" << nOff
              << " depletedCount=" << g_nDepleted << " avgFracAtDeath="
              << (g_nDepleted ? g_sumFracAtDeath / g_nDepleted : -1.0) << std::endl;
}

static void
PeriodicEnergyReport(double period)
{
    EnergyReport();
    Simulator::Schedule(Seconds(period), &PeriodicEnergyReport, period);
}

static void
PollEnergy(double period)
{
    // a UAV dies when its battery reaches the low-battery threshold (or, with
    // --nsPredictiveOff=1, when ns-3's energy model switches itself to OFF). Death is counted
    // at that instant; the real PHY is switched off at the first poll where it is IDLE, so no
    // transmission/reception is interrupted half-way (avoids an ns-3.48 abort).
    for (size_t i = 0; i < g_sources.size(); ++i)
    {
        Ptr<WifiNetDevice> wd = (i < g_uavDev.GetN()) ? DynamicCast<WifiNetDevice>(g_uavDev.Get(i)) : nullptr;
        if (!g_depleted[i])
        {
            double frac = g_sources[i]->GetRemainingEnergy() / g_sources[i]->GetInitialEnergy();
            Ptr<WifiRadioEnergyModel> m =
                (i < g_models.GetN()) ? DynamicCast<WifiRadioEnergyModel>(g_models.Get(i)) : nullptr;
            bool modelOff = m && m->GetCurrentState() == WifiPhyState::OFF;
            if (modelOff || frac <= g_lowThreshold + 1e-9)
            {
                if (i < g_clients.size() && g_clients[i])
                    g_txBytesAtDeath[i] = g_clients[i]->GetTotalTx();
                g_depleted[i] = true;
                ++g_nDepleted;
                g_sumFracAtDeath += frac;
                if (g_firstDepletion < 0)
                    g_firstDepletion = Simulator::Now().GetSeconds();
            }
        }
        if (g_depleted[i] && !g_phyOffDone[i] && wd && wd->GetPhy())
        {
            Ptr<WifiPhy> phy = wd->GetPhy();
            if (phy->IsStateOff())
                g_phyOffDone[i] = true;
            else if (phy->IsStateIdle())
            {
                phy->SetOffMode();
                g_phyOffDone[i] = true;
            }
        }
    }
    Simulator::Schedule(Seconds(period), &PollEnergy, period);
}


// ---------- MAC outcome of data frames (local indicator for adaptive selection)
static uint64_t g_macAcked = 0, g_macDropped = 0;

static void
MacAcked(Ptr<const WifiMpdu> mpdu)
{
    if (mpdu && mpdu->GetHeader().IsData())
        ++g_macAcked;
}

static void
MacDropped(WifiMacDropReason, Ptr<const WifiMpdu> mpdu)
{
    if (mpdu && mpdu->GetHeader().IsData())
        ++g_macDropped;
}

// ---------- diagnostics (FANET_DIAG): where data packets are lost, path length of delivered packets
static bool g_diag = false;
static double g_diagT0 = 0.0;
static uint64_t g_dgMacDrop = 0, g_dgIpDrop[8] = {0, 0, 0, 0, 0, 0, 0, 0}, g_dgRx = 0, g_dgHopSum = 0;
static std::map<uint32_t, uint64_t> g_dgHopHist;

static bool
IsDataUdp(Ptr<Packet> c, Ipv4Header* ipOut = nullptr)
{
    Ipv4Header ip;
    if (c->RemoveHeader(ip) == 0 || ip.GetProtocol() != UdpL4Protocol::PROT_NUMBER)
        return false;
    UdpHeader u;
    c->RemoveHeader(u);
    if (ipOut)
        *ipOut = ip;
    return u.GetDestinationPort() == DATA_PORT;
}

static void
DiagMacDrop(WifiMacDropReason, Ptr<const WifiMpdu> mpdu)
{
    if (!mpdu || !mpdu->GetHeader().IsData() || Simulator::Now().GetSeconds() < g_diagT0)
        return;
    Ptr<Packet> c = mpdu->GetPacket()->Copy();
    LlcSnapHeader llc;
    if (c->RemoveHeader(llc) == 0 || llc.GetType() != 0x0800)
        return;
    if (IsDataUdp(c))
        ++g_dgMacDrop;
}

static void
DiagIpDrop(const Ipv4Header& h, Ptr<const Packet> p, Ipv4L3Protocol::DropReason r, Ptr<Ipv4>, uint32_t)
{
    if (Simulator::Now().GetSeconds() < g_diagT0 || h.GetProtocol() != UdpL4Protocol::PROT_NUMBER)
        return;
    Ptr<Packet> c = p->Copy();
    UdpHeader u;
    if (c->PeekHeader(u) == 0 || u.GetDestinationPort() != DATA_PORT)
        return;
    ++g_dgIpDrop[std::min<uint32_t>(7, uint32_t(r))];
}

static void
DiagDeliver(const Ipv4Header& h, Ptr<const Packet> p, uint32_t)
{
    if (Simulator::Now().GetSeconds() < g_diagT0 || h.GetProtocol() != UdpL4Protocol::PROT_NUMBER)
        return;
    UdpHeader u;
    if (p->PeekHeader(u) == 0 || u.GetDestinationPort() != DATA_PORT)
        return;
    uint32_t hops = 64 - h.GetTtl() + 1;
    ++g_dgRx;
    g_dgHopSum += hops;
    ++g_dgHopHist[hops];
}

// ---------- periodic samples after the warm-up (neighbours within nominal range, MAC queue)
static NodeContainer g_uavNodes;
static NetDeviceContainer g_allUavDev;
static double g_nominalRange = 250.0;
static double g_sumNeighbours = 0.0, g_sumQueue = 0.0;
static double g_sumDistBs = 0.0; // 3-D distance UAV -> base station
static Vector g_bsXyz;
static uint64_t g_nNbSamples = 0, g_nQSamples = 0;
// --connRanges (diagnostic, off by default): per sample and range r, which UAVs have a multi-hop path to
// the base station over links of length <= r (geometric graph); summarised at the end as # CONN lines
static std::vector<double> g_connRanges;
static std::vector<std::vector<std::vector<char>>> g_conn; // [range][uav][sample]

// ---------- scheduled UAV failures (--failFrac); empty unless enabled
static std::vector<bool> g_failed;
static std::vector<bool> g_failPhyOff;
static std::vector<double> g_failTime;

static bool
UavAlive(uint32_t i)
{
    if (!g_failed.empty() && i < g_failed.size() && g_failed[i])
        return false;
    return g_depleted.empty() || i >= g_depleted.size() || !g_depleted[i];
}

static void
SampleLocalState(double period)
{
    uint32_t n = g_uavNodes.GetN();
    for (uint32_t i = 0; i < n; ++i)
    {
        if (!UavAlive(i))
            continue;
        Vector pi = g_uavNodes.Get(i)->GetObject<MobilityModel>()->GetPosition();
        uint32_t deg = 0;
        for (uint32_t j = 0; j < n; ++j)
        {
            if (j == i || !UavAlive(j))
                continue;
            Vector pj = g_uavNodes.Get(j)->GetObject<MobilityModel>()->GetPosition();
            if (CalculateDistance(pi, pj) <= g_nominalRange)
                ++deg;
        }
        g_sumNeighbours += deg;
        g_sumDistBs += CalculateDistance(pi, g_bsXyz);
        ++g_nNbSamples;
        Ptr<WifiNetDevice> wd = DynamicCast<WifiNetDevice>(g_allUavDev.Get(i));
        if (wd && wd->GetMac() && wd->GetMac()->GetTxop())
        {
            g_sumQueue += wd->GetMac()->GetTxop()->GetWifiMacQueue()->GetNPackets();
            ++g_nQSamples;
        }
    }
    if (!g_connRanges.empty())
    {
        std::vector<Vector> pos(n);
        for (uint32_t i = 0; i < n; ++i)
            pos[i] = g_uavNodes.Get(i)->GetObject<MobilityModel>()->GetPosition();
        g_conn.resize(g_connRanges.size(), std::vector<std::vector<char>>(n));
        for (size_t ri = 0; ri < g_connRanges.size(); ++ri)
        {
            double r = g_connRanges[ri];
            std::vector<char> seen(n, 0);
            std::vector<uint32_t> stack;
            for (uint32_t i = 0; i < n; ++i) // first hop: UAVs within r of the base station
                if (UavAlive(i) && CalculateDistance(pos[i], g_bsXyz) <= r)
                {
                    seen[i] = 1;
                    stack.push_back(i);
                }
            while (!stack.empty())
            {
                uint32_t u = stack.back();
                stack.pop_back();
                for (uint32_t j = 0; j < n; ++j)
                    if (!seen[j] && UavAlive(j) && CalculateDistance(pos[u], pos[j]) <= r)
                    {
                        seen[j] = 1;
                        stack.push_back(j);
                    }
            }
            for (uint32_t i = 0; i < n; ++i)
                g_conn[ri][i].push_back(seen[i]);
        }
    }
    Simulator::Schedule(Seconds(period), &SampleLocalState, period);
}

// # CONN r=<m> frac=<share of (UAV, sample) with a path to the base station> w5/w20=<share with a path
// within the next 5 / 20 samples (s)> part=<share of samples in which at least one UAV has no path>
static void
PrintConnectivity()
{
    for (size_t ri = 0; ri < g_conn.size(); ++ri)
    {
        uint64_t tot = 0, on = 0, w5 = 0, w20 = 0;
        size_t ns = g_conn[ri].empty() ? 0 : g_conn[ri][0].size();
        std::vector<char> part(ns, 0);
        for (const auto& s : g_conn[ri])
        {
            int next = -1; // index of the next sample with a path (scan backwards)
            std::vector<int> nxt(s.size(), -1);
            for (int t = int(s.size()) - 1; t >= 0; --t)
            {
                if (s[t])
                    next = t;
                nxt[t] = next;
            }
            for (size_t t = 0; t < s.size(); ++t)
            {
                ++tot;
                on += s[t];
                w5 += nxt[t] >= 0 && nxt[t] - int(t) <= 5;
                w20 += nxt[t] >= 0 && nxt[t] - int(t) <= 20;
                if (!s[t])
                    part[t] = 1;
            }
        }
        uint64_t np = 0;
        for (char c : part)
            np += c;
        std::cout << "# CONN r=" << g_connRanges[ri] << " frac=" << (tot ? double(on) / tot : 0.0)
                  << " w5=" << (tot ? double(w5) / tot : 0.0) << " w20=" << (tot ? double(w20) / tot : 0.0)
                  << " part=" << (ns ? double(np) / ns : 0.0) << std::endl;
    }
}

// ---------- warm-up snapshot of every cumulative counter
// ---------- time spent by every UAV radio in each WifiPhy state, within [warmup, simTime]
static double g_stateT0 = 0.0, g_stateT1 = 0.0;
static std::set<uint32_t> g_uavIds;
static double g_stateTime[8] = {0, 0, 0, 0, 0, 0, 0, 0}; // indexed by WifiPhyState
static std::map<uint32_t, double> g_stateLastEnd;          // node id -> end of last traced state

static void
PhyStateTrace(std::string ctx, Time start, Time duration, WifiPhyState state)
{
    // context: /NodeList/<id>/DeviceList/...
    uint32_t id = std::stoul(ctx.substr(10, ctx.find('/', 10) - 10));
    if (!g_uavIds.count(id) || unsigned(state) >= 8)
        return;
    double a = std::max(start.GetSeconds(), g_stateT0);
    double b = std::min((start + duration).GetSeconds(), g_stateT1);
    if (b > a)
        g_stateTime[unsigned(state)] += b - a;
    g_stateLastEnd[id] = (start + duration).GetSeconds();
}

// the trace reports a state when it ends: add the state each UAV radio is in at simTime
static void
CloseOpenStates()
{
    for (uint32_t id : g_uavIds)
    {
        Ptr<Node> n = NodeList::GetNode(id);
        for (uint32_t d = 0; d < n->GetNDevices(); ++d)
        {
            Ptr<WifiNetDevice> w = DynamicCast<WifiNetDevice>(n->GetDevice(d));
            if (!w || !w->GetPhy() || !w->GetPhy()->GetState())
                continue;
            unsigned st = unsigned(w->GetPhy()->GetState()->GetState());
            auto it = g_stateLastEnd.find(id);
            double a = std::max(it == g_stateLastEnd.end() ? 0.0 : it->second, g_stateT0);
            if (st < 8 && g_stateT1 > a)
                g_stateTime[st] += g_stateT1 - a;
        }
    }
}

static double
EnergyModelDefault(const std::string& attr)
{
    TypeId tid = TypeId::LookupByName("ns3::WifiRadioEnergyModel");
    TypeId::AttributeInformation info;
    if (tid.LookupAttributeByName(attr, &info))
    {
        DoubleValue v;
        v.DeserializeFromString(info.initialValue->SerializeToString(info.checker), info.checker);
        return v.Get();
    }
    return 0.0;
}

static double g_radioJAtWarmup = 0.0;

struct FlowSnap
{
    uint64_t tx = 0, rx = 0, rxBytes = 0;
    double delaySum = 0.0;
    std::vector<uint32_t> hist; // delay histogram bin counts (1 ms bins)
};

static std::map<FlowId, FlowSnap> g_warmFlows;
static uint64_t g_warmDataTx = 0, g_warmDataFwd = 0, g_warmCtrlBytes = 0;
static uint64_t g_warmCtrl = 0, g_warmCtrlType[5] = {0, 0, 0, 0, 0}, g_warmAcked = 0, g_warmDropped = 0;

static void
TakeWarmupSnapshot(Ptr<FlowMonitor> fm)
{
    fm->CheckForLostPackets();
    for (const auto& kv : fm->GetFlowStats())
    {
        FlowSnap s;
        s.tx = kv.second.txPackets;
        s.rx = kv.second.rxPackets;
        s.rxBytes = kv.second.rxBytes;
        s.delaySum = kv.second.delaySum.GetSeconds();
        for (uint32_t b = 0; b < kv.second.delayHistogram.GetNBins(); ++b)
            s.hist.push_back(kv.second.delayHistogram.GetBinCount(b));
        g_warmFlows[kv.first] = s;
    }
    g_warmCtrl = g_ctrlTx;
    for (int k = 0; k < 5; ++k)
        g_warmCtrlType[k] = g_ctrlByType[k];
    g_warmAcked = g_macAcked;
    g_warmDropped = g_macDropped;
    g_warmDataTx = g_dataTx;
    g_warmDataFwd = g_dataFwd;
    g_warmUpTx = g_upTx; // AGRI
    g_warmUpFwd = g_upFwd;
    g_warmPhyData1 = g_phyData1; // PATH
    g_warmPhyData2 = g_phyData2;
    g_warmTtlDrop1 = g_ttlDrop1;
    g_warmTtlDrop2 = g_ttlDrop2;
    g_warmCtrlBytes = g_ctrlBytes;
    for (uint32_t k = 0; k < g_models.GetN(); ++k)
        if (auto m = DynamicCast<WifiRadioEnergyModel>(g_models.Get(k)))
            g_radioJAtWarmup += m->GetTotalEnergyConsumption();
    for (uint32_t i = 0; i < g_clients.size(); ++i)
        g_txBytesAtWarmup[i] = g_clients[i]->GetTotalTx();
    for (uint32_t i = 0; i < g_prioClients.size(); ++i)
        g_prioTxAtWarmup[i] = g_prioClients[i]->GetTotalTx();
}

// ---------- optional cumulative report every W seconds (stationarity check)
static Ptr<FlowMonitor> g_fm;
static Ipv4Address g_bsAddr;

static void
WindowReport(double period)
{
    g_fm->CheckForLostPackets();
    uint64_t tx = 0, rx = 0;
    for (const auto& kv : g_fm->GetFlowStats())
    {
        tx += kv.second.txPackets;
        rx += kv.second.rxPackets;
    }
    // instantaneous spatial state, to tell mobility transients from protocol warm-up
    double sumD = 0.0, sumNb = 0.0;
    uint32_t n = g_uavNodes.GetN(), alive = 0;
    for (uint32_t i = 0; i < n; ++i)
    {
        if (!UavAlive(i))
            continue;
        ++alive;
        Vector pi = g_uavNodes.Get(i)->GetObject<MobilityModel>()->GetPosition();
        sumD += CalculateDistance(pi, g_bsXyz);
        for (uint32_t j = 0; j < n; ++j)
            if (j != i && UavAlive(j) &&
                CalculateDistance(pi, g_uavNodes.Get(j)->GetObject<MobilityModel>()->GetPosition()) <= g_nominalRange)
                sumNb += 1.0;
    }
    std::cout << "# WIN t=" << Simulator::Now().GetSeconds() << " tx=" << tx << " rx=" << rx
              << " ctrl=" << g_ctrlTx << " distBs=" << (alive ? sumD / alive : 0.0)
              << " nb=" << (alive ? sumNb / alive : 0.0) << std::endl;
    Simulator::Schedule(Seconds(period), &WindowReport, period);
}

static double
Percentile(const std::vector<std::pair<double, uint64_t>>& bins, double q)
{
    uint64_t total = 0;
    for (const auto& b : bins)
        total += b.second;
    if (total == 0)
        return 0.0;
    uint64_t target = static_cast<uint64_t>(std::ceil(q * total));
    uint64_t acc = 0;
    for (const auto& b : bins)
    {
        acc += b.second;
        if (acc >= target)
            return b.first;
    }
    return bins.back().first;
}

// ============================================================================================
// ---------- failures, per-second delivery series, priority class
static void
FailUav(uint32_t i)
{
    if (i < g_clients.size() && g_clients[i])
        g_txBytesAtDeath[i] = g_clients[i]->GetTotalTx();
    g_failed[i] = true;
}

static void
PollFailures(double period)
{
    // the PHY of a failed UAV is switched off at the first poll where it is IDLE (as PollEnergy)
    for (uint32_t i = 0; i < g_failed.size(); ++i)
    {
        if (!g_failed[i] || g_failPhyOff[i])
            continue;
        Ptr<WifiNetDevice> wd = DynamicCast<WifiNetDevice>(g_allUavDev.Get(i));
        if (!wd || !wd->GetPhy())
            continue;
        Ptr<WifiPhy> phy = wd->GetPhy();
        if (phy->IsStateOff())
            g_failPhyOff[i] = true;
        else if (phy->IsStateIdle())
        {
            phy->SetOffMode();
            g_failPhyOff[i] = true;
        }
    }
    Simulator::Schedule(Seconds(period), &PollFailures, period);
}

static std::map<uint32_t, std::pair<uint64_t, uint64_t>> g_secSeries; // send second -> (tx, rx), port 9

static void
SeriesTxTrace(uint32_t i, Ptr<const Packet>, const Address&, const Address&)
{
    if (UavAlive(i))
        g_secSeries[uint32_t(Simulator::Now().GetSeconds())].first++;
}

static std::set<std::pair<uint32_t, uint32_t>> g_seriesSeen; // (source, seq), duplicates not counted

static void
SeriesRxTrace(Ptr<const Packet> p, const Address& from, const Address&)
{
    if (p->GetSize() == 0)
        return;
    SeqTsHeader st;
    p->PeekHeader(st);
    if (!g_seriesSeen
             .insert({InetSocketAddress::IsMatchingType(from) ? InetSocketAddress::ConvertFrom(from).GetIpv4().Get() : 0u,
                      st.GetSeq()})
             .second)
        return;
    g_secSeries[uint32_t(st.GetTs().GetSeconds())].second++;
}

// --mobCheck=1: every second, max distance member -> group reference point (rpgm) and
// number of position samples outside [0, area] x [0, areaY]
static double g_mcMaxGroup = 0.0, g_mcArea = 0.0, g_mcAreaY = 0.0, g_mcMinZ = 1e9, g_mcMaxZ = -1e9;
static uint64_t g_mcOut = 0, g_mcN = 0;

static void
MobCheck()
{
    for (uint32_t i = 0; i < g_uavNodes.GetN(); ++i)
    {
        Ptr<MobilityModel> m = g_uavNodes.Get(i)->GetObject<MobilityModel>();
        Vector p = m->GetPosition();
        ++g_mcN;
        if (p.x < -1e-6 || p.x > g_mcArea + 1e-6 || p.y < -1e-6 || p.y > g_mcAreaY + 1e-6)
            ++g_mcOut;
        g_mcMinZ = std::min(g_mcMinZ, p.z);
        g_mcMaxZ = std::max(g_mcMaxZ, p.z);
        if (auto hm = DynamicCast<HierarchicalMobilityModel>(m))
            g_mcMaxGroup = std::max(g_mcMaxGroup, CalculateDistance(p, hm->GetParent()->GetPosition()));
    }
    Simulator::Schedule(Seconds(1.0), &MobCheck);
}

// ---------- AGRI: leader relay (member -> leader, port 9; leader -> base station, port 11)
static uint64_t
AgKey(uint32_t uav, uint32_t seq)
{
    return (uint64_t(uav) << 32) | seq;
}

static std::map<uint64_t, std::pair<uint64_t, double>> g_agRelayMap; // (lot, relay seq) -> (key, orig ts)

static void
AgLeaderRx(uint32_t lot, Ptr<const Packet> p, const Address& from, const Address&)
{
    if (p->GetSize() == 0 || !InetSocketAddress::IsMatchingType(from))
        return;
    SeqTsHeader st;
    p->PeekHeader(st);
    auto ia = g_agUavOfAddr.find(InetSocketAddress::ConvertFrom(from).GetIpv4().Get());
    if (ia == g_agUavOfAddr.end())
        return;
    uint32_t src = ia->second;
    if (!g_agRx1Seen.insert({src, st.GetSeq()}).second)
        return; // duplicate (not relayed twice)
    double ts = st.GetTs().GetSeconds();
    bool counted = ts >= g_agWarmup;
    if (counted)
    {
        double d = Simulator::Now().GetSeconds() - ts;
        g_agRx1++;
        g_agRx1Lot[lot]++;
        g_agD1Sum += d;
        g_agD1Hist[uint32_t(d * 1000.0)]++;
    }
    if (lot < g_agUpSock.size() && g_agUpSock[lot])
    {
        uint64_t rk = (uint64_t(lot) << 40) | g_agRelayAll;
        g_agRelayMap[rk] = {AgKey(src, st.GetSeq()), ts};
        if (counted)
        {
            g_agTx2++;
            g_agTx2Lot[lot]++;
        }
        Ptr<Packet> q = Create<Packet>(g_agPktSize > 12 ? g_agPktSize - 12 : 0);
        SeqTsHeader h;
        h.SetSeq(uint32_t(g_agRelayAll));
        q->AddHeader(h);
        g_agRelayAll++;
        g_agUpSock[lot]->Send(q);
    }
}

static void
AgBsRx(Ptr<const Packet> p, const Address& from, const Address&)
{
    if (p->GetSize() == 0 || !InetSocketAddress::IsMatchingType(from))
        return;
    SeqTsHeader st;
    p->PeekHeader(st);
    auto ia = g_agUavOfAddr.find(InetSocketAddress::ConvertFrom(from).GetIpv4().Get());
    if (ia == g_agUavOfAddr.end() || g_agPerLot == 0)
        return;
    uint32_t lot = ia->second / g_agPerLot;
    uint64_t rk = (uint64_t(lot) << 40) | st.GetSeq();
    auto it = g_agRelayMap.find(rk);
    if (it == g_agRelayMap.end() || !g_agRx2Seen.insert(rk).second)
        return;
    double orig = it->second.second;
    if (orig < g_agWarmup)
        return;
    double now = Simulator::Now().GetSeconds();
    g_agRx2++;
    g_agRx2Lot[lot]++;
    g_agD2Sum += now - st.GetTs().GetSeconds();
    g_agDeSum += now - orig;
    g_agDeHist[uint32_t((now - orig) * 1000.0)]++;
}

static void
AgLotCheck(double lotSize, uint32_t lotsX, double leaderZ)
{
    for (uint32_t i = 0; i < g_uavNodes.GetN(); ++i)
    {
        uint32_t lot = i / g_agPerLot;
        double x0 = (lot % lotsX) * lotSize, y0 = (lot / lotsX) * lotSize;
        Vector p = g_uavNodes.Get(i)->GetObject<MobilityModel>()->GetPosition();
        ++g_agLotN;
        if (i % g_agPerLot == 0)
        {
            Vector c(x0 + lotSize / 2, y0 + lotSize / 2, leaderZ);
            g_agLeaderMaxDrift = std::max(g_agLeaderMaxDrift, CalculateDistance(p, c));
        }
        else
        {
            double ox = std::max({0.0, x0 - p.x, p.x - (x0 + lotSize)});
            double oy = std::max({0.0, y0 - p.y, p.y - (y0 + lotSize)});
            g_agLotMaxOut = std::max(g_agLotMaxOut, std::max(ox, oy));
        }
    }
    Simulator::Schedule(Seconds(1.0), &AgLotCheck, lotSize, lotsX, leaderZ);
}

static double
SeriesPdr(double t0, double t1)
{
    uint64_t tx = 0, rx = 0;
    for (const auto& kv : g_secSeries)
        if (kv.first >= t0 && kv.first < t1)
        {
            tx += kv.second.first;
            rx += kv.second.second;
        }
    return tx ? 100.0 * rx / tx : -1.0;
}

int
FanetMain(int argc, char* argv[], const std::string& defaultProto, const RoutingFactory& makeRouting)
{
    std::string proto = defaultProto;
    uint32_t nUav = 20, run = 1;
    double area = 1000.0, range = 250.0, vmin = 5.0, vmax = 20.0;
    double rate = 4.0, simTime = 200.0;
    double energyJ = 0.0; // 0 = no energy model
    bool energyDebug = false;
    bool nsPredictiveOff = false; // true = original ns-3 predictive switch-to-OFF
    uint32_t pktSize = 512;
    std::string routingAttrs = "";
    std::string mobility = "rwp";  // rwp | gm
    double gmAlpha = 0.85, zMin = 80.0, zMax = 120.0;
    std::string bsPos = "center";  // center | edge
    double energyRandMin = 1.0;    // initial energy = energyJ * U[energyRandMin, 1]
    double warmup = 0.0;           // traffic metrics cover [warmup, simTime]
    double windowReport = 0.0;     // print cumulative counters every W s (0 = off)
    double totalLoad = 0.0;        // total packets/s of all UAVs (> 0 overrides rate)
    // scenario options for case studies; every default = base scenario
    double areaY = 0.0;            // 0 = square area
    uint32_t groupSize = 8;        // rpgm
    double groupRadius = 50.0;     // rpgm: max distance member -> group reference point
    double laneShift = 100.0;      // patrol: lateral move at each turn (m)
    uint32_t prioFlows = 0;        // number of UAVs with an extra priority flow (port 10)
    double prioRate = 10.0;        // packets/s of each priority flow
    double failFrac = 0.0;         // fraction of UAVs that fail
    double failStart = 60.0, failEnd = 150.0; // failure instants ~ U[failStart, failEnd]
    bool mobCheck = false;
    bool series = false;           // print per-second telemetry tx/rx (by send second)
    // ns-2.35-like layers (off by default)
    bool ns2Phy = false;           // TwoRayGround 914 MHz, h = 1.5 m, hard RX threshold, CS range
    double ns2CsRange = 550.0;     // carrier-sense range of ns-2.35 defaults (CSThresh_ 1.559e-11 W)
    double ns2Boost = 30.0;        // dB added to Pt and to both thresholds: reception above the RX
                                   // threshold is (almost) error-free as in ns-2; geometry unchanged
    bool ns2Mac = false;           // 802.11 as ns-2.35 defaults: RTS/CTS for every unicast, IFQ 50 p
    uint32_t ns2DataMbps = 1;      // Mac/802_11 dataRate_ (ns-2.35 default 1 Mb), basicRate_ 1 Mb
    uint32_t ifqLen = 50;          // Queue/DropTail/PriQueue limit (packets)
    std::string traffic = "bs";    // bs: every UAV -> base station | pairs: cbrgen-like UAV -> UAV
    uint32_t nFlows = 0;           // pairs: number of flows (0 = nUav), flow k: UAV k -> UAV k+1
    double startMax = 0.0;         // > 0: flow k starts at U[1, startMax] s (cbrgen: U[0, 180])
    double pause = 0.0;            // rwp pause time (s), setdest -p
    std::string ifq = "fq";        // with --ns2Mac: fq (ns-3 default FqCoDel above a MAC
                                   // queue of ifqLen) | droptail (FIFO ifqLen, MAC holds 1) | prio (pfifo_fast
                                   // ifqLen: routing packets first as ns-2 PriQueue, needs CtrlPriority=6)
    uint32_t retryLimit = 0;       // WifiMac::FrameRetryLimit (0 = ns-3 default 7)
    std::string connRanges = "";   // diagnostic: comma-separated link ranges (m) for # CONN, "" = off
    // AGRI: agricultural teams (experiment E4); defaults keep every scenario
    std::string topology = "free"; // free (all earlier scenarios) | lots (one UAV team per lot) | chain
    uint32_t chainH = 2, chainRows = 3;     // CHAIN: lattice of chainRows x (chainH + 1) UAVs
    double chainDx = 200.0, chainDy = 150.0, chainJitter = 20.0, chainSpeed = 2.0;
    uint32_t lotsX = 2, lotsY = 2; // lot grid
    double lotSize = 400.0;        // side of a lot (m)
    uint32_t perLot = 9;           // UAVs per team (first one = leader)
    bool leaderHover = true;       // leader hovers near the lot centre at zMax, random drift <= leaderDrift
    double leaderDrift = 20.0;     // half side of the drift square (m), 1 m/s
    std::string uplink = "fanet";  // fanet: leader relays to the base station over the FANET | oob: not simulated

    CommandLine cmd(__FILE__);
    cmd.AddValue("protocol", "AODV|DSDV|AOMDV|PMAODV|QMAODV (depends on the module)", proto);
    cmd.AddValue("nUav", "number of UAVs", nUav);
    cmd.AddValue("run", "RNG run number (seed)", run);
    cmd.AddValue("area", "side of the square area (m)", area);
    cmd.AddValue("range", "radio range (m)", range);
    FanetChannelConfig chCfg;
    AddFanetChannelArgs(cmd, chCfg);
    cmd.AddValue("vmin", "min speed (m/s)", vmin);
    cmd.AddValue("vmax", "max speed (m/s)", vmax);
    cmd.AddValue("rate", "packets/s per UAV", rate);
    cmd.AddValue("pktSize", "payload bytes", pktSize);
    cmd.AddValue("simTime", "simulation time (s)", simTime);
    cmd.AddValue("energyJ", "initial energy per UAV in J (0 = no energy model)", energyJ);
    cmd.AddValue("nsPredictiveOff",
                 "keep ns-3's predictive switch-to-OFF of WifiRadioEnergyModel "
                 "(needs the ns3-patches/wifi-radio-energy-model patch)",
                 nsPredictiveOff);
    cmd.AddValue("energyDebug", "print energy diagnostics every 10 s and at the end", energyDebug);
    cmd.AddValue("routingAttrs", "routing attributes, e.g. \"MaxPaths=3;AdaptiveEpsilon=false\"", routingAttrs);
    cmd.AddValue("mobility", "rwp (random waypoint 2-D), rwp3d (random waypoint 3-D), gm (Gauss-Markov 3-D), rpgm, patrol", mobility);
    cmd.AddValue("gmAlpha", "Gauss-Markov memory alpha", gmAlpha);
    cmd.AddValue("zMin", "gm minimum altitude (m)", zMin);
    cmd.AddValue("zMax", "gm maximum altitude (m)", zMax);
    cmd.AddValue("bsPos", "base station at the area centre or at the middle of an edge", bsPos);
    cmd.AddValue("energyRandMin", "initial energy = energyJ * U[energyRandMin, 1]", energyRandMin);
    cmd.AddValue("warmup", "traffic metrics cover [warmup, simTime] (s)", warmup);
    cmd.AddValue("windowReport", "print cumulative tx/rx every W s (0 = off)", windowReport);
    cmd.AddValue("totalLoad", "total offered load in packets/s (> 0: rate = totalLoad / nUav)", totalLoad);
    cmd.AddValue("areaY", "side y of a rectangular area (m), 0 = square (area x area)", areaY);
    cmd.AddValue("groupSize", "rpgm group size", groupSize);
    cmd.AddValue("groupRadius", "rpgm max distance member - group reference point (m)", groupRadius);
    cmd.AddValue("laneShift", "patrol lateral move at each turn (m)", laneShift);
    cmd.AddValue("prioFlows", "UAVs with an extra priority flow to the base station (port 10)", prioFlows);
    cmd.AddValue("prioRate", "packets/s of each priority flow", prioRate);
    cmd.AddValue("failFrac", "fraction of UAVs that fail (PHY off) in [failStart, failEnd]", failFrac);
    cmd.AddValue("failStart", "earliest failure (s)", failStart);
    cmd.AddValue("failEnd", "latest failure (s)", failEnd);
    cmd.AddValue("series", "print the per-second telemetry delivery series (# SERIES)", series);
    cmd.AddValue("mobCheck", "print mobility checks (group distance, out-of-area samples)", mobCheck);
    cmd.AddValue("ns2Phy", "ns-2.35-like PHY (TwoRayGround, hard RX threshold at --range, CS range)", ns2Phy);
    cmd.AddValue("ns2CsRange", "carrier-sense range of --ns2Phy (m)", ns2CsRange);
    cmd.AddValue("ns2Boost", "dB added to Pt and thresholds of --ns2Phy (0 = ns-2 absolute values)", ns2Boost);
    cmd.AddValue("ns2Mac", "ns-2.35-like MAC (RTS/CTS always, IFQ --ifqLen, no MAC queue lifetime)", ns2Mac);
    cmd.AddValue("ns2DataMbps", "data rate of --ns2Mac (1 or 2 Mbit/s)", ns2DataMbps);
    cmd.AddValue("ifqLen", "interface queue length of --ns2Mac (packets)", ifqLen);
    cmd.AddValue("traffic", "bs (every UAV -> base station) or pairs (cbrgen-like UAV k -> UAV k+1)", traffic);
    cmd.AddValue("nFlows", "number of flows of --traffic=pairs (0 = nUav)", nFlows);
    cmd.AddValue("startMax", "> 0: flow start ~ U[1, startMax] s (cbrgen-like)", startMax);
    cmd.AddValue("pause", "random waypoint pause time (s)", pause);
    cmd.AddValue("ifq", "interface queue of --ns2Mac: fq | droptail | prio", ifq);
    cmd.AddValue("retryLimit", "WifiMac::FrameRetryLimit (0 = default)", retryLimit);
    cmd.AddValue("connRanges", "diagnostic: link ranges (m), e.g. 130,195,220,245,250, for # CONN lines", connRanges);
    cmd.AddValue("topology", "AGRI: free (default), lots (UAV teams, one per lot, member -> leader) or chain", topology);
    cmd.AddValue("chainH", "CHAIN: minimum hop count source -> destination (lattice columns - 1)", chainH);
    cmd.AddValue("chainRows", "CHAIN: lattice rows (= number of flows, row r: column 0 -> column chainH)", chainRows);
    cmd.AddValue("chainDx", "CHAIN: column spacing (m)", chainDx);
    cmd.AddValue("chainDy", "CHAIN: row spacing (m)", chainDy);
    cmd.AddValue("chainJitter", "CHAIN: half side of the random-walk square around each lattice point (m)", chainJitter);
    cmd.AddValue("chainSpeed", "CHAIN: random-walk speed (m/s)", chainSpeed);
    cmd.AddValue("lotsX", "AGRI: lots along x", lotsX);
    cmd.AddValue("lotsY", "AGRI: lots along y", lotsY);
    cmd.AddValue("lotSize", "AGRI: side of a lot (m)", lotSize);
    cmd.AddValue("perLot", "AGRI: UAVs per team, leader included", perLot);
    cmd.AddValue("leaderHover", "AGRI: leader hovers near the lot centre (1) or moves like a member (0)", leaderHover);
    cmd.AddValue("leaderDrift", "AGRI: leader drift half side (m)", leaderDrift);
    cmd.AddValue("uplink", "AGRI: fanet (leader relays over the FANET, port 11) or oob (out-of-band, not simulated)", uplink);
    cmd.Parse(argc, argv);
    {
        std::stringstream cs(connRanges);
        std::string tok;
        while (std::getline(cs, tok, ','))
            if (!tok.empty())
                g_connRanges.push_back(std::stod(tok));
    }
    NS_ABORT_MSG_IF(topology != "free" && topology != "lots" && topology != "chain", "topology must be free, lots or chain");
    const bool lots = topology == "lots";
    const bool chain = topology == "chain";
    if (chain)
    {
        // CHAIN (review 2): static lattice with small random walks; row r of column 0 sends to row r of
        // column chainH, so the shortest route has chainH hops when 2 chainDx > range > chainDx
        NS_ABORT_MSG_IF(chainH < 1 || chainRows < 1 || chainDx <= 0 || chainDy <= 0, "bad chain parameters");
        NS_ABORT_MSG_IF(traffic != "bs" || prioFlows > 0 || failFrac > 0 || series || totalLoad > 0,
                        "chain: no --traffic, --prioFlows, --failFrac, --series, --totalLoad");
        nUav = chainRows * (chainH + 1);
        area = chainH * chainDx;
        areaY = std::max(1.0, (chainRows - 1) * chainDy);
        mobility = "gm"; // placeholder: the chain mobility is set below
    }
    if (lots)
    {
        NS_ABORT_MSG_IF(uplink != "fanet" && uplink != "oob", "uplink must be fanet or oob");
        NS_ABORT_MSG_IF(perLot < 2 || lotsX < 1 || lotsY < 1 || lotSize <= 0, "bad lot parameters");
        NS_ABORT_MSG_IF(traffic != "bs" || prioFlows > 0 || failFrac > 0 || series || totalLoad > 0,
                        "lots: no --traffic, --prioFlows, --failFrac, --series, --totalLoad");
        nUav = lotsX * lotsY * perLot;
        area = lotsX * lotSize;
        areaY = lotsY * lotSize;
        mobility = "gm"; // members: Gauss-Markov inside their lot
    }
    NS_ABORT_MSG_IF(mobility != "rwp" && mobility != "rwp3d" && mobility != "gm" && mobility != "rpgm" && mobility != "patrol",
                    "mobility must be rwp, rwp3d, gm, rpgm or patrol");
    NS_ABORT_MSG_IF(bsPos != "center" && bsPos != "edge" && bsPos != "end", "bsPos must be center, edge or end");
    NS_ABORT_MSG_IF(prioFlows > nUav, "prioFlows must be <= nUav");
    NS_ABORT_MSG_IF(failFrac < 0 || failFrac > 1 || failEnd < failStart, "bad failure parameters");
    const bool rect = areaY > 0.0;
    if (!rect)
        areaY = area;
    NS_ABORT_MSG_IF(warmup < 0 || warmup >= simTime, "warmup must be in [0, simTime)");
    NS_ABORT_MSG_IF(traffic != "bs" && traffic != "pairs", "traffic must be bs or pairs");
    NS_ABORT_MSG_IF(traffic == "pairs" && (prioFlows > 0 || nUav < 2), "pairs: no priority flows, nUav >= 2");
    NS_ABORT_MSG_IF(ns2DataMbps != 1 && ns2DataMbps != 2, "ns2DataMbps must be 1 or 2");
    NS_ABORT_MSG_IF(ifq != "fq" && ifq != "droptail" && ifq != "prio", "ifq must be fq, droptail or prio");
    NS_ABORT_MSG_IF(ifq != "fq" && !ns2Mac, "--ifq needs --ns2Mac");
    if (nFlows == 0 || nFlows > nUav)
        nFlows = nUav;
    const bool pairs = traffic == "pairs";
    if (totalLoad > 0.0)
        rate = totalLoad / nUav; // density experiments at constant total load

    RngSeedManager::SetSeed(12345);
    RngSeedManager::SetRun(run);

    NodeContainer uavs, bs, all;
    uavs.Create(nUav);
    bs.Create(1);
    all.Add(uavs);
    all.Add(bs);
    g_uavNodes = uavs;

    // ---------- mobility (common random numbers: fixed stream indices)
    std::ostringstream u, uy;
    u << "ns3::UniformRandomVariable[Min=0.0|Max=" << area << "]";
    uy << "ns3::UniformRandomVariable[Min=0.0|Max=" << areaY << "]"; // = u for a square area
    std::ostringstream sp;
    sp << "ns3::UniformRandomVariable[Min=" << vmin << "|Max=" << vmax << "]";
    MobilityHelper mob;
    if (!lots && !chain && mobility == "rwp")
    {
        ObjectFactory pf;
        pf.SetTypeId("ns3::RandomRectanglePositionAllocator");
        pf.Set("X", StringValue(u.str()));
        pf.Set("Y", StringValue(uy.str()));
        Ptr<PositionAllocator> pa = pf.Create()->GetObject<PositionAllocator>();
        pa->AssignStreams(1000);
        mob.SetPositionAllocator(pa);
        mob.SetMobilityModel("ns3::RandomWaypointMobilityModel",
                             "Speed", StringValue(sp.str()),
                             "Pause", StringValue("ns3::ConstantRandomVariable[Constant=" + std::to_string(pause) + "]"),
                             "PositionAllocator", PointerValue(pa));
    }
    else if (!lots && !chain && mobility == "rwp3d")
    {
        // random waypoint in the 3-D box [0,area] x [0,areaY] x [zMin,zMax]
        std::ostringstream z;
        z << "ns3::UniformRandomVariable[Min=" << zMin << "|Max=" << zMax << "]";
        ObjectFactory pf;
        pf.SetTypeId("ns3::RandomBoxPositionAllocator");
        pf.Set("X", StringValue(u.str()));
        pf.Set("Y", StringValue(uy.str()));
        pf.Set("Z", StringValue(z.str()));
        Ptr<PositionAllocator> pa = pf.Create()->GetObject<PositionAllocator>();
        pa->AssignStreams(1000);
        mob.SetPositionAllocator(pa);
        mob.SetMobilityModel("ns3::RandomWaypointMobilityModel",
                             "Speed", StringValue(sp.str()),
                             "Pause", StringValue("ns3::ConstantRandomVariable[Constant=" + std::to_string(pause) + "]"),
                             "PositionAllocator", PointerValue(pa));
    }
    else if (!lots && !chain && mobility == "gm")
    {
        // Gauss-Markov, 3-D box [0,area]^2 x [zMin,zMax], reflecting borders
        std::ostringstream z;
        z << "ns3::UniformRandomVariable[Min=" << zMin << "|Max=" << zMax << "]";
        ObjectFactory pf;
        pf.SetTypeId("ns3::RandomBoxPositionAllocator");
        pf.Set("X", StringValue(u.str()));
        pf.Set("Y", StringValue(uy.str()));
        pf.Set("Z", StringValue(z.str()));
        Ptr<PositionAllocator> pa = pf.Create()->GetObject<PositionAllocator>();
        pa->AssignStreams(1000);
        mob.SetPositionAllocator(pa);
        mob.SetMobilityModel("ns3::GaussMarkovMobilityModel",
                             "Bounds", BoxValue(Box(0, area, 0, areaY, zMin, zMax)),
                             "TimeStep", TimeValue(Seconds(1.0)),
                             "Alpha", DoubleValue(gmAlpha),
                             "MeanVelocity", StringValue(sp.str()),
                             "MeanDirection", StringValue("ns3::UniformRandomVariable[Min=0.0|Max=6.283185307]"),
                             "MeanPitch", StringValue("ns3::UniformRandomVariable[Min=-0.05|Max=0.05]"),
                             "NormalVelocity", StringValue("ns3::NormalRandomVariable[Mean=0.0|Variance=4.0|Bound=8.0]"),
                             "NormalDirection", StringValue("ns3::NormalRandomVariable[Mean=0.0|Variance=0.2|Bound=1.0]"),
                             "NormalPitch", StringValue("ns3::NormalRandomVariable[Mean=0.0|Variance=0.02|Bound=0.3]"));
    }
    if (chain)
    {
        // CHAIN: UAV i at column i / chainRows, row i % chainRows, height zMax, random walk around the point
        for (uint32_t i = 0; i < nUav; ++i)
        {
            Ptr<ConstantPositionMobilityModel> c = CreateObject<ConstantPositionMobilityModel>();
            c->SetPosition(Vector((i / chainRows) * chainDx, (i % chainRows) * chainDy, zMax));
            Ptr<RandomWalk2dMobilityModel> off = CreateObject<RandomWalk2dMobilityModel>();
            off->SetAttribute("Bounds", RectangleValue(Rectangle(-chainJitter, chainJitter, -chainJitter, chainJitter)));
            off->SetAttribute("Mode", StringValue("Time"));
            off->SetAttribute("Time", TimeValue(Seconds(2.0)));
            std::ostringstream cs;
            cs << "ns3::ConstantRandomVariable[Constant=" << chainSpeed << "]";
            off->SetAttribute("Speed", StringValue(cs.str()));
            off->SetPosition(Vector(0, 0, 0));
            off->AssignStreams(2800 + 5 * i);
            Ptr<HierarchicalMobilityModel> hm = CreateObject<HierarchicalMobilityModel>();
            hm->SetParent(c);
            hm->SetChild(off);
            uavs.Get(i)->AggregateObject(hm);
        }
    }
    else if (lots)
    {
        // AGRI: team k works on lot k (k = kx + lotsX * ky). Members: Gauss-Markov (same parameters as gm)
        // bounded by their lot, random start inside it. Leader (first UAV of a team): hovers at
        // (lot centre, zMax) with a random drift in a square of half side leaderDrift at 1 m/s.
        Ptr<UniformRandomVariable> lu = CreateObject<UniformRandomVariable>();
        lu->SetStream(1300);
        for (uint32_t i = 0; i < nUav; ++i)
        {
            uint32_t lot = i / perLot;
            double x0 = (lot % lotsX) * lotSize, y0 = (lot / lotsX) * lotSize;
            if (leaderHover && i % perLot == 0)
            {
                Ptr<ConstantPositionMobilityModel> c = CreateObject<ConstantPositionMobilityModel>();
                c->SetPosition(Vector(x0 + lotSize / 2, y0 + lotSize / 2, zMax));
                Ptr<RandomWalk2dMobilityModel> off = CreateObject<RandomWalk2dMobilityModel>();
                off->SetAttribute("Bounds", RectangleValue(Rectangle(-leaderDrift, leaderDrift, -leaderDrift, leaderDrift)));
                off->SetAttribute("Mode", StringValue("Time"));
                off->SetAttribute("Time", TimeValue(Seconds(2.0)));
                off->SetAttribute("Speed", StringValue("ns3::ConstantRandomVariable[Constant=1.0]"));
                off->SetPosition(Vector(0, 0, 0));
                off->AssignStreams(2800 + 5 * i);
                Ptr<HierarchicalMobilityModel> hm = CreateObject<HierarchicalMobilityModel>();
                hm->SetParent(c);
                hm->SetChild(off);
                uavs.Get(i)->AggregateObject(hm);
                continue;
            }
            ObjectFactory f;
            f.SetTypeId("ns3::GaussMarkovMobilityModel");
            f.Set("Bounds", BoxValue(Box(x0, x0 + lotSize, y0, y0 + lotSize, zMin, zMax)));
            f.Set("TimeStep", TimeValue(Seconds(1.0)));
            f.Set("Alpha", DoubleValue(gmAlpha));
            f.Set("MeanVelocity", StringValue(sp.str()));
            f.Set("MeanDirection", StringValue("ns3::UniformRandomVariable[Min=0.0|Max=6.283185307]"));
            f.Set("MeanPitch", StringValue("ns3::UniformRandomVariable[Min=-0.05|Max=0.05]"));
            f.Set("NormalVelocity", StringValue("ns3::NormalRandomVariable[Mean=0.0|Variance=4.0|Bound=8.0]"));
            f.Set("NormalDirection", StringValue("ns3::NormalRandomVariable[Mean=0.0|Variance=0.2|Bound=1.0]"));
            f.Set("NormalPitch", StringValue("ns3::NormalRandomVariable[Mean=0.0|Variance=0.02|Bound=0.3]"));
            Ptr<MobilityModel> m = f.Create()->GetObject<MobilityModel>();
            m->SetPosition(Vector(lu->GetValue(x0, x0 + lotSize), lu->GetValue(y0, y0 + lotSize), lu->GetValue(zMin, zMax)));
            m->AssignStreams(2000 + 10 * i);
            uavs.Get(i)->AggregateObject(m);
        }
    }
    else if (mobility == "rwp" || mobility == "rwp3d" || mobility == "gm")
    {
        mob.Install(uavs);
        mob.AssignStreams(uavs, 2000);
    }
    else if (mobility == "rpgm")
    {
        // reference point group mobility. Each group of groupSize UAVs follows a Gauss-Markov
        // reference point (same parameters as gm, kept groupRadius inside the area); a member is at
        // reference point + offset, the offset doing a 2-D random walk in a square of half side
        // groupRadius/sqrt(2) (distance member - reference point <= groupRadius).
        const double r = groupRadius, h = groupRadius / std::sqrt(2.0);
        NS_ABORT_MSG_IF(2 * r >= area || 2 * r >= areaY, "groupRadius too large for the area");
        Ptr<UniformRandomVariable> gu = CreateObject<UniformRandomVariable>();
        gu->SetStream(1100);
        std::vector<Ptr<MobilityModel>> refs;
        uint32_t nGroups = (nUav + groupSize - 1) / groupSize;
        for (uint32_t g = 0; g < nGroups; ++g)
        {
            ObjectFactory f;
            f.SetTypeId("ns3::GaussMarkovMobilityModel");
            f.Set("Bounds", BoxValue(Box(r, area - r, r, areaY - r, zMin, zMax)));
            f.Set("TimeStep", TimeValue(Seconds(1.0)));
            f.Set("Alpha", DoubleValue(gmAlpha));
            f.Set("MeanVelocity", StringValue(sp.str()));
            f.Set("MeanDirection", StringValue("ns3::UniformRandomVariable[Min=0.0|Max=6.283185307]"));
            f.Set("MeanPitch", StringValue("ns3::UniformRandomVariable[Min=-0.05|Max=0.05]"));
            f.Set("NormalVelocity", StringValue("ns3::NormalRandomVariable[Mean=0.0|Variance=4.0|Bound=8.0]"));
            f.Set("NormalDirection", StringValue("ns3::NormalRandomVariable[Mean=0.0|Variance=0.2|Bound=1.0]"));
            f.Set("NormalPitch", StringValue("ns3::NormalRandomVariable[Mean=0.0|Variance=0.02|Bound=0.3]"));
            Ptr<MobilityModel> ref = f.Create()->GetObject<MobilityModel>();
            ref->SetPosition(Vector(gu->GetValue(r, area - r), gu->GetValue(r, areaY - r), gu->GetValue(zMin, zMax)));
            ref->AssignStreams(2100 + 10 * g);
            refs.push_back(ref);
        }
        for (uint32_t i = 0; i < nUav; ++i)
        {
            Ptr<RandomWalk2dMobilityModel> off = CreateObject<RandomWalk2dMobilityModel>();
            off->SetAttribute("Bounds", RectangleValue(Rectangle(-h, h, -h, h)));
            off->SetAttribute("Mode", StringValue("Time"));
            off->SetAttribute("Time", TimeValue(Seconds(2.0)));
            off->SetAttribute("Speed", StringValue("ns3::UniformRandomVariable[Min=1.0|Max=3.0]"));
            off->SetPosition(Vector(gu->GetValue(-h, h), gu->GetValue(-h, h), 0.0));
            off->AssignStreams(2800 + 5 * i);
            Ptr<HierarchicalMobilityModel> hm = CreateObject<HierarchicalMobilityModel>();
            hm->SetParent(refs[i / groupSize]);
            hm->SetChild(off);
            uavs.Get(i)->AggregateObject(hm);
        }
    }
    else // patrol
    {
        // lane patrol (lawn-mower / corridor). Each UAV flies back and forth along x on its lane,
        // random start and direction, speed U[vmin, vmax] per leg, lane moved by U[-laneShift,
        // laneShift] at each turn, constant altitude U[zMin, zMax].
        Ptr<UniformRandomVariable> pu = CreateObject<UniformRandomVariable>();
        pu->SetStream(1200);
        for (uint32_t i = 0; i < nUav; ++i)
        {
            Ptr<WaypointMobilityModel> wm = CreateObject<WaypointMobilityModel>();
            double x = pu->GetValue(0, area), y = pu->GetValue(0, areaY), z = pu->GetValue(zMin, zMax);
            bool right = pu->GetValue(0, 1) < 0.5;
            double tt = 0.0;
            wm->AddWaypoint(Waypoint(Seconds(0), Vector(x, y, z)));
            while (tt < simTime + 1.0)
            {
                double v = pu->GetValue(vmin, vmax);
                double xe = right ? area : 0.0;
                tt += std::max(0.1, std::fabs(xe - x)) / v;
                x = xe;
                wm->AddWaypoint(Waypoint(Seconds(tt), Vector(x, y, z)));
                double ny = std::min(areaY, std::max(0.0, y + pu->GetValue(-laneShift, laneShift)));
                tt += std::max(0.1, std::fabs(ny - y)) / v;
                y = ny;
                wm->AddWaypoint(Waypoint(Seconds(tt), Vector(x, y, z)));
                right = !right;
            }
            uavs.Get(i)->AggregateObject(wm);
        }
    }
    MobilityHelper fixed;
    fixed.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    fixed.Install(bs);
    Vector bsXyz = (bsPos == "center") ? Vector(area / 2, areaY / 2, 0)
                   : (bsPos == "edge") ? Vector(area / 2, 0, 0)
                                       : Vector(0, areaY / 2, 0); // end of a corridor
    if (chain)
        bsXyz = Vector(-1.0e5, 0, 0); // CHAIN: no base station traffic, keep the node out of range
    bs.Get(0)->GetObject<MobilityModel>()->SetPosition(bsXyz);
    g_bsXyz = bsXyz;
    if (mobCheck)
    {
        g_mcArea = area;
        g_mcAreaY = areaY;
        Simulator::Schedule(Seconds(0.5), &MobCheck);
    }

    // ---------- 802.11b ad hoc, 2 Mbit/s
    if (ns2Mac)
    {
        // ns-2.35 IFQ (Queue/DropTail/PriQueue, ifqLen_ 50) sits above the MAC and never expires a
        // packet; ARP holds one packet per unresolved neighbour. (PriQueue's priority for routing
        // packets has no equivalent in a non-QoS ns-3 MAC and is not modelled.)
        Config::SetDefault("ns3::WifiMacQueue::MaxSize",
                           QueueSizeValue(QueueSize(std::to_string(ifq == "fq" ? ifqLen : 1u) + "p")));
        Config::SetDefault("ns3::WifiMacQueue::MaxDelay", TimeValue(Seconds(10000.0)));
        Config::SetDefault("ns3::ArpCache::PendingQueueSize", UintegerValue(1));
    }
    if (retryLimit > 0)
        Config::SetDefault("ns3::WifiMac::FrameRetryLimit", UintegerValue(retryLimit));
    WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211b);
    if (ns2Mac)
        wifi.SetRemoteStationManager("ns3::ConstantRateWifiManager",
                                     "DataMode", StringValue(ns2DataMbps == 1 ? "DsssRate1Mbps" : "DsssRate2Mbps"),
                                     "ControlMode", StringValue("DsssRate1Mbps"),
                                     "RtsCtsThreshold", UintegerValue(0)); // RTSThreshold_ 0
    // (ns-3.48 has one WifiMac::FrameRetryLimit, default 7 = ns-2 ShortRetryLimit_; ns-2 retries a data
    // frame sent after RTS/CTS LongRetryLimit_ = 4 times -- left at 7, see NS2_vs_ns3 doc)
    else
        wifi.SetRemoteStationManager("ns3::ConstantRateWifiManager",
                                     "DataMode", StringValue("DsssRate2Mbps"),
                                     "ControlMode", StringValue("DsssRate1Mbps"));
    YansWifiChannelHelper ch;
    YansWifiPhyHelper phy;
    chCfg.range = range;
    if (ns2Phy)
    {
        // ns-2.35 wireless defaults: Propagation/TwoRayGround, freq_ 914 MHz, antenna Z_ 1.5 m,
        // gains 1, L_ 1, Pt_ 0.28183815 W; RXThresh_ = Pr(range), CSThresh_ = Pr(ns2CsRange) (250 m and
        // 550 m with the defaults). ns-2 decodes every frame above RXThresh_ unless it collides; ns-3
        // computes an SINR, so Pt and both thresholds are raised by ns2Boost dB to keep the thermal
        // noise from failing frames near the edge (interference still counts).
        const double lambda = 299792458.0 / 914e6, h = 1.5, ptW = 0.28183815;
        auto prDbm = [&](double d) {
            double dc = 4 * M_PI * h * h / lambda;
            double pr = d <= dc ? ptW * std::pow(lambda / (4 * M_PI * d), 2) : ptW * std::pow(h, 4) / std::pow(d, 4);
            return 10 * std::log10(pr) + 30.0;
        };
        const double ptDbm = 10 * std::log10(ptW) + 30.0 + ns2Boost;
        const double rxThr = prDbm(range) + ns2Boost, csThr = prDbm(ns2CsRange) + ns2Boost;
        ch.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel");
        ch.AddPropagationLoss("ns3::TwoRayGroundPropagationLossModel",
                              "Frequency", DoubleValue(914e6),
                              "SystemLoss", DoubleValue(1.0),
                              "HeightAboveZ", DoubleValue(h));
        phy.Set("TxPowerStart", DoubleValue(ptDbm));
        phy.Set("TxPowerEnd", DoubleValue(ptDbm));
        // YansWifiChannel drops a signal below RxSensitivity + 10 log10(22/20) (802.11b: 22 MHz) before the
        // PHY sees it, so RxSensitivity is set at the CS threshold (a weaker signal is ignored, as below
        // CSThresh_ in ns-2); decoding stops at RXThresh_ through the preamble-detection RSSI minimum, and a
        // signal between the two only keeps the medium busy (CcaEdThreshold). Checked with
        // scratch/pmqmsa-test-range.cc: decoded at 249 m, not at 251 m; carrier sensed at 549 m, not at 551 m.
        phy.Set("RxSensitivity", DoubleValue(csThr - 10 * std::log10(22.0 / 20.0) - 0.01));
        phy.Set("CcaSensitivity", DoubleValue(rxThr));
        phy.Set("CcaEdThreshold", DoubleValue(csThr - 0.01));
        phy.SetPreambleDetectionModel("ns3::ThresholdPreambleDetectionModel",
                                      "MinimumRssi", DoubleValue(rxThr - 0.01),
                                      "Threshold", DoubleValue(4.0));
        std::cout << "# NS2PHY ptDbm=" << ptDbm << " rxThrDbm=" << rxThr << " csThrDbm=" << csThr
                  << " boost=" << ns2Boost << std::endl;
    }
    else
        ConfigureFanetChannel(ch, phy, chCfg); // --channel=range (default) | fading
    phy.SetChannel(ch.Create());
    WifiMacHelper mac;
    mac.SetType("ns3::AdhocWifiMac");
    NetDeviceContainer dev = wifi.Install(phy, mac, all);
    for (uint32_t i = 0; i < nUav; ++i)
        g_allUavDev.Add(dev.Get(i));
    g_nominalRange = range;

    // ---------- battery + 802.11 radio energy model on every UAV (not on the base station)
    if (energyJ > 0.0)
    {
        BasicEnergySourceHelper batt;
        batt.Set("BasicEnergySourceInitialEnergyJ", DoubleValue(energyJ));
        batt.Set("BasicEnergyLowBatteryThreshold", DoubleValue(g_lowThreshold));
        energy::EnergySourceContainer sources = batt.Install(uavs);
        if (energyRandMin < 1.0)
        {
            // heterogeneous batteries, same draw for every protocol (stream 4000)
            Ptr<UniformRandomVariable> er = CreateObject<UniformRandomVariable>();
            er->SetStream(4000);
            for (uint32_t i = 0; i < sources.GetN(); ++i)
                DynamicCast<energy::BasicEnergySource>(sources.Get(i))
                    ->SetInitialEnergy(energyJ * er->GetValue(energyRandMin, 1.0));
        }
        NetDeviceContainer uavDev;
        for (uint32_t i = 0; i < nUav; ++i)
            uavDev.Add(dev.Get(i));
        WifiRadioEnergyModelHelper radio; // depletion -> WifiPhy::SetOffMode
        // depletion decided by the battery low threshold only (see ns3-patches/)
        radio.Set("PredictiveSwitchToOff", BooleanValue(nsPredictiveOff));
        radio.SetDepletionCallback(MakeCallback(&NoOpDepletion));
        g_models = radio.Install(uavDev, sources); // keep for diagnostics
        g_uavDev = uavDev;
        if (energyDebug)
            Simulator::Schedule(Seconds(10.0), &PeriodicEnergyReport, 10.0);
        for (uint32_t i = 0; i < sources.GetN(); ++i)
            g_sources.push_back(DynamicCast<energy::BasicEnergySource>(sources.Get(i)));
        g_depleted.assign(g_sources.size(), false);
        g_phyOffDone.assign(g_sources.size(), false);
        Simulator::Schedule(Seconds(0.1), &PollEnergy, 0.1); // 0.1 s
    }

    // ---------- routing + IP
    auto routing = makeRouting(proto, ParseAttrs(routingAttrs));
    InternetStackHelper stack;
    if (routing)
        stack.SetRoutingHelper(*routing);
    stack.Install(all);
    if (g_postStackInstall)
        g_postStackInstall(all); // DSR
    // explicit random streams of the IP stack and of the routing protocol (per node, fixed base): the
    // draws of one protocol do not shift those of another, so two protocols that behave alike give
    // identical runs
    stack.AssignStreams(all, 5000);
    if (g_routingStreams)
        for (uint32_t i = 0; i < all.GetN(); ++i)
            g_routingStreams(NodeContainer(all.Get(i)), 6000 + 10 * int64_t(i));
    if (ifq != "fq")
    {
        // the IFQ of ns-2 above a MAC that holds the frame in service (installed before
        // Ipv4AddressHelper::Assign, which would otherwise add the ns-3 default FqCoDel)
        TrafficControlHelper tch;
        tch.SetRootQueueDisc(ifq == "prio" ? "ns3::PfifoFastQueueDisc" : "ns3::FifoQueueDisc",
                             "MaxSize", QueueSizeValue(QueueSize(std::to_string(ifqLen) + "p")));
        tch.Install(dev);
    }
    Ipv4AddressHelper addr("10.1.0.0", "255.255.0.0");
    Ipv4InterfaceContainer ifs = addr.Assign(dev);
    Ipv4Address bsAddr = ifs.GetAddress(nUav);
    g_bsAddr = bsAddr;

    // ---------- traffic: every UAV -> base station, CBR over UDP
    // --traffic=pairs: nFlows cbrgen-like flows UAV k -> UAV (k+1) mod nUav; a UAV that is not a
    // source keeps a client that never starts (so every per-UAV vector keeps its index)
    const uint16_t port = 9;
    UdpServerHelper server(port);
    NodeContainer sinks; // AGRI: team leaders receive the members' traffic
    if (lots)
        for (uint32_t i = 0; i < nUav; i += perLot)
            sinks.Add(uavs.Get(i));
    ApplicationContainer sa =
        server.Install(lots ? sinks : ((pairs || chain) ? NodeContainer(uavs) : NodeContainer(bs.Get(0))));
    sa.Start(Seconds(0.0));
    sa.Stop(Seconds(simTime));
    g_appWarmup = warmup;
    for (uint32_t k = 0; k < sa.GetN(); ++k)
        sa.Get(k)->TraceConnectWithoutContext("RxWithAddresses", MakeCallback(&AppRxTrace));
    Ptr<UniformRandomVariable> st = CreateObject<UniformRandomVariable>();
    st->SetStream(3000);
    for (uint32_t i = 0; i < nUav; ++i)
    {
        UdpClientHelper client(lots    ? ifs.GetAddress(i - i % perLot)
                               : chain ? ifs.GetAddress(chainRows * chainH + i % chainRows)
                                       : (pairs ? ifs.GetAddress((i + 1) % nUav) : bsAddr),
                               port);
        client.SetAttribute("Interval", TimeValue(Seconds(1.0 / rate)));
        client.SetAttribute("PacketSize", UintegerValue(pktSize));
        client.SetAttribute("MaxPackets", UintegerValue(4294967295u));
        ApplicationContainer ca = client.Install(uavs.Get(i));
        double t0 = 1.0 + st->GetValue(0.0, 1.0 / rate);
        if (startMax > 1.0)
            t0 = st->GetValue(1.0, startMax);
        if (pairs && i >= nFlows)
            t0 = simTime + 1.0; // not a source
        if (lots && i % perLot == 0)
            t0 = simTime + 1.0; // AGRI: a leader only collects and relays
        if (chain && i >= chainRows)
            t0 = simTime + 1.0; // CHAIN: only column 0 sends
        ca.Start(Seconds(t0));
        ca.Stop(Seconds(simTime));
        g_clients.push_back(DynamicCast<UdpClient>(ca.Get(0)));
    }
    g_txBytesAtDeath.assign(nUav, 0);
    g_txBytesAtWarmup.assign(nUav, 0);
    if (lots)
    {
        // AGRI: relay at every leader (port 9 -> port 11 of the base station), counters per lot
        const uint32_t nLots = lotsX * lotsY;
        g_agWarmup = warmup;
        g_agPerLot = perLot;
        g_agPktSize = pktSize;
        g_agRx1Lot.assign(nLots, 0);
        g_agTx2Lot.assign(nLots, 0);
        g_agRx2Lot.assign(nLots, 0);
        for (uint32_t i = 0; i < nUav; ++i)
            g_agUavOfAddr[ifs.GetAddress(i).Get()] = i;
        g_agUpSock.assign(nLots, nullptr);
        for (uint32_t k = 0; k < nLots; ++k)
        {
            sa.Get(k)->TraceConnectWithoutContext("RxWithAddresses", MakeBoundCallback(&AgLeaderRx, k));
            if (uplink == "fanet")
            {
                Ptr<Socket> so = Socket::CreateSocket(uavs.Get(k * perLot), UdpSocketFactory::GetTypeId());
                so->Bind();
                so->Connect(InetSocketAddress(bsAddr, UPLINK_PORT));
                g_agUpSock[k] = so;
            }
        }
        if (uplink == "fanet")
        {
            UdpServerHelper up(UPLINK_PORT);
            ApplicationContainer ua = up.Install(bs.Get(0));
            ua.Start(Seconds(0.0));
            ua.Stop(Seconds(simTime + 1.0));
            ua.Get(0)->TraceConnectWithoutContext("RxWithAddresses", MakeCallback(&AgBsRx));
        }
        if (mobCheck)
            Simulator::Schedule(Seconds(0.5), &AgLotCheck, lotSize, lotsX, zMax);
    }

    // ---------- priority flows (port 10) from prioFlows evenly spaced UAVs
    const uint16_t prioPort = 10;
    std::vector<bool> isPrio(nUav, false);
    if (prioFlows > 0)
    {
        UdpServerHelper ps(prioPort);
        ApplicationContainer pa = ps.Install(bs.Get(0));
        pa.Start(Seconds(0.0));
        pa.Stop(Seconds(simTime));
        if (g_appMetrics)
            pa.Get(0)->TraceConnectWithoutContext("RxWithAddresses", MakeCallback(&PrioRxTrace));
        Ptr<UniformRandomVariable> pst = CreateObject<UniformRandomVariable>();
        pst->SetStream(3100);
        for (uint32_t k = 0; k < prioFlows; ++k)
        {
            uint32_t i = k * nUav / prioFlows;
            isPrio[i] = true;
            UdpClientHelper client(bsAddr, prioPort);
            client.SetAttribute("Interval", TimeValue(Seconds(1.0 / prioRate)));
            client.SetAttribute("PacketSize", UintegerValue(pktSize));
            client.SetAttribute("MaxPackets", UintegerValue(4294967295u));
            ApplicationContainer ca = client.Install(uavs.Get(i));
            ca.Start(Seconds(1.0 + pst->GetValue(0.0, 1.0 / prioRate)));
            ca.Stop(Seconds(simTime));
            g_prioClients.push_back(DynamicCast<UdpClient>(ca.Get(0)));
            g_prioTxAtWarmup.push_back(0);
        }
    }
    // ---------- scheduled failures of round(failFrac * nUav) UAVs (never a priority source)
    uint32_t nFail = 0;
    if (failFrac > 0.0)
    {
        g_failed.assign(nUav, false);
        g_failPhyOff.assign(nUav, false);
        g_failTime.assign(nUav, -1.0);
        std::vector<uint32_t> cand;
        for (uint32_t i = 0; i < nUav; ++i)
            if (!isPrio[i])
                cand.push_back(i);
        Ptr<UniformRandomVariable> fu = CreateObject<UniformRandomVariable>();
        fu->SetStream(5000);
        for (uint32_t k = cand.size(); k > 1; --k) // Fisher-Yates
            std::swap(cand[k - 1], cand[std::min<uint32_t>(k - 1, uint32_t(fu->GetValue(0, k)))]);
        nFail = std::min<uint32_t>(cand.size(), uint32_t(std::lround(failFrac * nUav)));
        for (uint32_t k = 0; k < nFail; ++k)
        {
            double tf = fu->GetValue(failStart, failEnd);
            g_failTime[cand[k]] = tf;
            Simulator::Schedule(Seconds(tf), &FailUav, cand[k]);
        }
        Simulator::Schedule(Seconds(0.1), &PollFailures, 0.1);
    }
    if (nFail > 0 || series)
    {
        for (uint32_t i = 0; i < nUav; ++i)
            g_clients[i]->TraceConnectWithoutContext("TxWithAddresses", MakeBoundCallback(&SeriesTxTrace, i));
        sa.Get(0)->TraceConnectWithoutContext("RxWithAddresses", MakeCallback(&SeriesRxTrace));
    }

    Config::ConnectWithoutContext("/NodeList/*/$ns3::Ipv4L3Protocol/Tx", MakeCallback(&Ipv4TxTrace));
    if (lots || chain) // PATH: observers only (no random numbers, no change of the simulated behaviour)
    {
        g_pathOn = true;
        g_pathWarmup = warmup;
        Config::ConnectWithoutContext("/NodeList/*/$ns3::Ipv4L3Protocol/LocalDeliver", MakeCallback(&PathLocalDeliver));
        Config::ConnectWithoutContext("/NodeList/*/$ns3::Ipv4L3Protocol/Drop", MakeCallback(&PathDrop));
        Config::ConnectWithoutContext("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Phy/PhyTxBegin",
                                      MakeCallback(&PathPhyTxBegin));
    }
    if (std::getenv("FANET_DIAG"))
    {
        g_diag = true;
        g_diagT0 = warmup;
        Config::ConnectWithoutContext("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/DroppedMpdu",
                                      MakeCallback(&DiagMacDrop));
        Config::ConnectWithoutContext("/NodeList/*/$ns3::Ipv4L3Protocol/Drop", MakeCallback(&DiagIpDrop));
        Config::ConnectWithoutContext("/NodeList/*/$ns3::Ipv4L3Protocol/LocalDeliver", MakeCallback(&DiagDeliver));
    }
    // MAC outcome of every data frame (read-only)
    Config::ConnectWithoutContext("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/AckedMpdu",
                                  MakeCallback(&MacAcked));
    Config::ConnectWithoutContext("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/DroppedMpdu",
                                  MakeCallback(&MacDropped));

    FlowMonitorHelper fmh;
    Ptr<FlowMonitor> fm = fmh.InstallAll();
    g_fm = fm;
    if (warmup > 0.0)
        Simulator::Schedule(Seconds(warmup), &TakeWarmupSnapshot, fm);
    Simulator::Schedule(Seconds(std::max(warmup, 1.0)), &SampleLocalState, 1.0);
    if (windowReport > 0.0)
        Simulator::Schedule(Seconds(windowReport), &WindowReport, windowReport);

    // radio state accounting (read-only trace)
    g_stateT0 = warmup;
    g_stateT1 = simTime;
    for (uint32_t i = 0; i < uavs.GetN(); ++i)
        g_uavIds.insert(uavs.Get(i)->GetId());
    Config::Connect("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Phy/State/State",
                    MakeCallback(&PhyStateTrace));

    Simulator::Stop(Seconds(simTime + 1.0));
    Simulator::Run();
    if (energyDebug && g_models.GetN() > 0)
        EnergyReport(); // final snapshot (printed before the CSV line)

    // ---------- metrics (data flows towards the base station only), minus the warm-up snapshot
    fm->CheckForLostPackets();
    auto cls = DynamicCast<Ipv4FlowClassifier>(fmh.GetClassifier());
    uint64_t tx = 0, rx = 0, rxBytes = 0;
    double delaySum = 0.0;
    std::map<uint32_t, uint64_t> hist; // 1-ms bin index -> packets
    for (const auto& kv : fm->GetFlowStats())
    {
        Ipv4FlowClassifier::FiveTuple t = cls->FindFlow(kv.first);
        if ((!pairs && !lots && !chain && t.destinationAddress != bsAddr) || t.destinationPort != port)
            continue;
        FlowSnap w;
        auto it = g_warmFlows.find(kv.first);
        if (it != g_warmFlows.end())
            w = it->second;
        tx += kv.second.txPackets - w.tx;
        rx += kv.second.rxPackets - w.rx;
        rxBytes += kv.second.rxBytes - w.rxBytes;
        delaySum += kv.second.delaySum.GetSeconds() - w.delaySum;
        const Histogram& h = kv.second.delayHistogram;
        for (uint32_t b = 0; b < h.GetNBins(); ++b)
        {
            uint64_t c = h.GetBinCount(b) - (b < w.hist.size() ? w.hist[b] : 0);
            if (c > 0)
                hist[b] += c;
        }
    }
    uint64_t fmTx = tx, fmRx = rx; // FlowMonitor values, kept for the # STD cross-check
    double fmDelaySum = delaySum;
    if (g_appMetrics)
    {
        // application-level counts; IP bytes = payload + UDP + IPv4 headers
        tx = 0;
        for (uint32_t i = 0; i < g_clients.size(); ++i)
            tx += (g_clients[i]->GetTotalTx() - ((warmup > 0.0) ? g_txBytesAtWarmup[i] : 0)) / pktSize;
        rx = g_appRx;
        rxBytes = g_appRx * (pktSize + 28);
        delaySum = g_appDelaySum;
        hist = g_appDelayHist;
    }
    double measured = simTime - warmup;
    uint64_t ctrl = g_ctrlTx - g_warmCtrl;
    double pdr = tx ? 100.0 * rx / tx : 0.0;
    double delayMs = rx ? 1000.0 * delaySum / rx : 0.0;
    double thr = rxBytes * 8.0 / measured / 1000.0;
    double nrl = rx ? double(ctrl) / rx : 0.0;

    // delay percentiles (1-ms bins), app-level counts and PDR of live UAVs only
    std::vector<std::pair<double, uint64_t>> bins;
    for (const auto& kv : hist)
        bins.emplace_back((kv.first + 0.5) * 1.0, kv.second); // bin centre in ms (DelayBinWidth 1 ms)
    uint64_t txApp = 0, txAlive = 0;
    for (uint32_t i = 0; i < g_clients.size(); ++i)
    {
        uint64_t end = g_clients[i]->GetTotalTx();
        uint64_t start = (warmup > 0.0) ? g_txBytesAtWarmup[i] : 0;
        bool dead = (!g_depleted.empty() && i < g_depleted.size() && g_depleted[i]) ||
                    (!g_failed.empty() && g_failed[i]); // failed UAVs
        uint64_t aliveEnd = dead ? std::max(start, std::min(end, g_txBytesAtDeath[i])) : end;
        txApp += (end - start) / pktSize;
        txAlive += (aliveEnd - start) / pktSize;
    }
    uint64_t acked = g_macAcked - g_warmAcked, dropped = g_macDropped - g_warmDropped;
    // standard metrics (CHUAN_HOA section 6) on their own line
    {
        CloseOpenStates();
        double radioJ = -1.0;
        if (g_models.GetN() > 0)
        {
            radioJ = -g_radioJAtWarmup;
            for (uint32_t k = 0; k < g_models.GetN(); ++k)
                if (auto m = DynamicCast<WifiRadioEnergyModel>(g_models.Get(k)))
                    radioJ += m->GetTotalEnergyConsumption();
        }
        const double V = 3.0; // BasicEnergySource default supply voltage
        double tIdle = g_stateTime[unsigned(WifiPhyState::IDLE)];
        double tCca = g_stateTime[unsigned(WifiPhyState::CCA_BUSY)];
        double tTx = g_stateTime[unsigned(WifiPhyState::TX)];
        double tRx = g_stateTime[unsigned(WifiPhyState::RX)];
        double tSw = g_stateTime[unsigned(WifiPhyState::SWITCHING)];
        double tSl = g_stateTime[unsigned(WifiPhyState::SLEEP)];
        double tOff = g_stateTime[unsigned(WifiPhyState::OFF)];
        double eIdle = V * EnergyModelDefault("IdleCurrentA") * tIdle;
        double eCca = V * EnergyModelDefault("CcaBusyCurrentA") * tCca;
        double eTx = V * EnergyModelDefault("TxCurrentA") * tTx;
        double eRx = V * EnergyModelDefault("RxCurrentA") * tRx;
        double eSw = V * EnergyModelDefault("SwitchingCurrentA") * tSw;
        double eSl = V * EnergyModelDefault("SleepCurrentA") * tSl;
        uint64_t dTx = g_dataTx - g_warmDataTx, dFwd = g_dataFwd - g_warmDataFwd;
        std::cout << "# STD controlPackets=" << ctrl << " controlBytes=" << g_ctrlBytes - g_warmCtrlBytes
                  << " dataTx=" << dTx << " dataForwards=" << dFwd
                  << " dataForwardsPerRx=" << (rx ? double(dFwd) / rx : 0.0)
                  << " delayMeanMs=" << delayMs << " delayMedMs=" << Percentile(bins, 0.5)
                  << " delayP95Ms=" << Percentile(bins, 0.95)
                  << " tIdleS=" << tIdle << " tCcaS=" << tCca << " tTxS=" << tTx << " tRxS=" << tRx
                  << " tSwitchS=" << tSw << " tSleepS=" << tSl << " tOffS=" << tOff
                  << " eIdleJ=" << eIdle << " eCcaJ=" << eCca << " eTxJ=" << eTx << " eRxJ=" << eRx
                  << " eSwitchJ=" << eSw << " eSleepJ=" << eSl
                  << " eRadioEstJ=" << eIdle + eCca + eTx + eRx + eSw + eSl
                  << " eRadioModelJ=" << radioJ << " metricsSource=" << (g_appMetrics ? "app" : "flowmon")
                  << " fmTx=" << fmTx << " fmRx=" << fmRx
                  << " fmDelayMeanMs=" << (fmRx ? 1000.0 * fmDelaySum / fmRx : 0.0) << " appRx=" << g_appRx << " appRxDup=" << g_appRxDup
                  << " appDelayMeanMs=" << (g_appRx ? 1000.0 * g_appDelaySum / g_appRx : 0.0) << std::endl;
    }
    if (g_diag)
    {
        std::cout << "# DIAG rx=" << g_dgRx << " meanHops=" << (g_dgRx ? double(g_dgHopSum) / g_dgRx : 0.0)
                  << " macDropData=" << g_dgMacDrop << " ipDrop=";
        for (int i = 0; i < 8; ++i)
            std::cout << (i ? "," : "") << g_dgIpDrop[i];
        std::cout << " hopHist=";
        bool first = true;
        for (const auto& [h, n] : g_dgHopHist)
        {
            std::cout << (first ? "" : ",") << h << ":" << n;
            first = false;
        }
        std::cout << std::endl;
    }
    if (ns2Phy || ns2Mac || pairs || startMax > 0.0 || pause > 0.0)
        std::cout << "# N2 ns2Phy=" << ns2Phy << " ns2Mac=" << ns2Mac << " ns2DataMbps=" << ns2DataMbps
                  << " ifqLen=" << ifqLen << " traffic=" << traffic << " nFlows=" << nFlows
                  << " startMax=" << startMax << " pause=" << pause << " ifq=" << ifq << " retryLimit=" << retryLimit
                  << std::endl;
    std::cout << "# METRICS warmup=" << warmup << " mobility=" << mobility << " channel=" << chCfg.channel
              << (rect ? " areaY=" + std::to_string(int(areaY)) : std::string())
              << " bsPos=" << bsPos << " txApp=" << txApp << " txAlive=" << txAlive
              << " pdrAlive=" << (txAlive ? 100.0 * rx / txAlive : 0.0)
              << " delayMedMs=" << Percentile(bins, 0.5) << " delayP95Ms=" << Percentile(bins, 0.95)
              << " rreq=" << g_ctrlByType[1] - g_warmCtrlType[1] << " rrep=" << g_ctrlByType[2] - g_warmCtrlType[2]
              << " rerr=" << g_ctrlByType[3] - g_warmCtrlType[3] << " macAcked=" << acked
              << " macDropped=" << dropped
              << " macAckRatio=" << (acked + dropped ? double(acked) / (acked + dropped) : 0.0)
              << " avgNeighbours=" << (g_nNbSamples ? g_sumNeighbours / g_nNbSamples : 0.0)
              << " avgMacQueue=" << (g_nQSamples ? g_sumQueue / g_nQSamples : 0.0)
              << " avgDistBs=" << (g_nNbSamples ? g_sumDistBs / g_nNbSamples : 0.0)
              << " rate=" << rate << " nakagamiM=" << chCfg.nakagamiM << " txPowerDbm=" << chCfg.txPowerDbm
              << std::endl;
    PrintConnectivity();

    if (prioFlows > 0)
    {
        // per-class metrics (FlowMonitor, after the warm-up): telemetry = port 9, priority = port 10
        for (uint16_t cp : {port, prioPort})
        {
            uint64_t ctx = 0, crx = 0;
            double cds = 0.0;
            std::map<uint32_t, uint64_t> ch;
            for (const auto& kv : fm->GetFlowStats())
            {
                Ipv4FlowClassifier::FiveTuple ft = cls->FindFlow(kv.first);
                if (ft.destinationAddress != bsAddr || ft.destinationPort != cp)
                    continue;
                FlowSnap w;
                auto it = g_warmFlows.find(kv.first);
                if (it != g_warmFlows.end())
                    w = it->second;
                ctx += kv.second.txPackets - w.tx;
                crx += kv.second.rxPackets - w.rx;
                cds += kv.second.delaySum.GetSeconds() - w.delaySum;
                const Histogram& hh = kv.second.delayHistogram;
                for (uint32_t b = 0; b < hh.GetNBins(); ++b)
                {
                    uint64_t c = hh.GetBinCount(b) - (b < w.hist.size() ? w.hist[b] : 0);
                    if (c > 0)
                        ch[b] += c;
                }
            }
            if (g_appMetrics) // DSR: application-level counts (unique receptions), FlowMonitor is blind
            {
                ctx = 0;
                if (cp == port)
                {
                    for (uint32_t i = 0; i < g_clients.size(); ++i)
                        ctx += (g_clients[i]->GetTotalTx() - ((warmup > 0.0) ? g_txBytesAtWarmup[i] : 0)) / pktSize;
                    crx = g_appRx;
                    cds = g_appDelaySum;
                    ch = g_appDelayHist;
                }
                else
                {
                    for (uint32_t i = 0; i < g_prioClients.size(); ++i)
                        ctx += (g_prioClients[i]->GetTotalTx() - ((warmup > 0.0) ? g_prioTxAtWarmup[i] : 0)) / pktSize;
                    crx = g_prioRx;
                    cds = g_prioDelaySum;
                    ch = g_prioDelayHist;
                }
            }
            std::vector<std::pair<double, uint64_t>> cb;
            for (const auto& kv : ch)
                cb.emplace_back(kv.first + 0.5, kv.second);
            std::cout << "# CLASS class=" << (cp == port ? "telemetry" : "priority") << " tx=" << ctx
                      << " rx=" << crx << " pdr=" << (ctx ? 100.0 * crx / ctx : 0.0)
                      << " delayMeanMs=" << (crx ? 1000.0 * cds / crx : 0.0)
                      << " delayP95Ms=" << Percentile(cb, 0.95) << std::endl;
        }
    }
    if (series)
    {
        std::cout << "# SERIES";
        for (const auto& kv : g_secSeries)
            std::cout << " " << kv.first << ":" << kv.second.first << ":" << kv.second.second;
        std::cout << std::endl;
    }
    if (mobCheck)
        std::cout << "# MOBCHECK samples=" << g_mcN << " outOfArea=" << g_mcOut
                  << " maxGroupDist=" << g_mcMaxGroup << " zMin=" << g_mcMinZ << " zMax=" << g_mcMaxZ
                  << std::endl;
    if (nFail > 0)
    {
        // delivery around the failures (telemetry of live sources, by send second)
        double pre = SeriesPdr(std::max(warmup, failStart - 30.0), failStart);
        double during = SeriesPdr(failStart, failEnd);
        double post = SeriesPdr(failEnd, simTime);
        double rec = -1.0;
        for (double t0 = failEnd; t0 + 5.0 <= simTime; t0 += 1.0)
        {
            double w = SeriesPdr(t0, t0 + 5.0);
            if (pre > 0 && w >= 0.9 * pre)
            {
                rec = t0 - failEnd;
                break;
            }
        }
        double lastFail = 0.0;
        for (double tf : g_failTime)
            lastFail = std::max(lastFail, tf);
        std::cout << "# FAIL nFail=" << nFail << " lastFail=" << lastFail << " pdrPre=" << pre << " pdrDuring=" << during
                  << " pdrPost=" << post << " recoveryS=" << rec << std::endl;
    }

    if (lots)
    {
        // AGRI: tier 1 = member -> leader (port 9), tier 2 = leader -> base station (port 11), e2e = both;
        // packets counted by their original send time in [warmup, simTime]; duplicates counted once
        uint64_t tx1 = 0;
        for (uint32_t i = 0; i < g_clients.size(); ++i)
            if (i % perLot != 0)
                tx1 += (g_clients[i]->GetTotalTx() - ((warmup > 0.0) ? g_txBytesAtWarmup[i] : 0)) / pktSize;
        std::vector<std::pair<double, uint64_t>> b1, be;
        for (const auto& kv : g_agD1Hist)
            b1.emplace_back(kv.first + 0.5, kv.second);
        for (const auto& kv : g_agDeHist)
            be.emplace_back(kv.first + 0.5, kv.second);
        bool fan = uplink == "fanet";
        uint64_t uTx = g_upTx - g_warmUpTx, uFwd = g_upFwd - g_warmUpFwd;
        uint64_t dFwd1 = g_dataFwd - g_warmDataFwd;
        auto lotList = [&](const std::vector<uint64_t>& v) {
            std::ostringstream o;
            for (size_t k = 0; k < v.size(); ++k)
                o << (k ? ":" : "") << v[k];
            return o.str();
        };
        std::cout << "# AGRI uplink=" << uplink << " lots=" << lotsX << "x" << lotsY << " lotSize=" << lotSize
                  << " perLot=" << perLot << " tx1=" << tx1 << " rx1=" << g_agRx1
                  << " pdr1=" << (tx1 ? 100.0 * g_agRx1 / tx1 : 0.0)
                  << " delay1MeanMs=" << (g_agRx1 ? 1000.0 * g_agD1Sum / g_agRx1 : 0.0)
                  << " delay1P95Ms=" << Percentile(b1, 0.95);
        if (fan)
            std::cout << " tx2=" << g_agTx2 << " rx2=" << g_agRx2 << " pdr2=" << (g_agTx2 ? 100.0 * g_agRx2 / g_agTx2 : 0.0)
                      << " delay2MeanMs=" << (g_agRx2 ? 1000.0 * g_agD2Sum / g_agRx2 : 0.0)
                      << " rxE2E=" << g_agRx2 << " pdrE2E=" << (tx1 ? 100.0 * g_agRx2 / tx1 : 0.0)
                      << " delayE2EMeanMs=" << (g_agRx2 ? 1000.0 * g_agDeSum / g_agRx2 : 0.0)
                      << " delayE2EP95Ms=" << Percentile(be, 0.95);
        else
            std::cout << " tx2=0 rx2=0 pdr2=nan delay2MeanMs=nan rxE2E=nan pdrE2E=nan delayE2EMeanMs=nan delayE2EP95Ms=nan";
        std::cout << " fwd1=" << dFwd1 << " fwdPerRx1=" << (g_agRx1 ? double(dFwd1) / g_agRx1 : 0.0)
                  << " upTx=" << uTx << " upFwd=" << uFwd
                  << " fwdPerRxE2E=" << (fan && g_agRx2 ? double(dFwd1 + uFwd) / g_agRx2 : 0.0)
                  << " nrlE2E=" << (fan && g_agRx2 ? double(ctrl) / g_agRx2 : 0.0)
                  << " nrl1=" << (g_agRx1 ? double(ctrl) / g_agRx1 : 0.0)
                  << " relayAll=" << g_agRelayAll << " rx1Lot=" << lotList(g_agRx1Lot)
                  << " tx2Lot=" << lotList(g_agTx2Lot) << " rx2Lot=" << lotList(g_agRx2Lot) << std::endl;
        if (mobCheck)
            std::cout << "# LOTCHECK samples=" << g_agLotN << " memberMaxOutM=" << g_agLotMaxOut
                      << " leaderMaxDriftM=" << g_agLeaderMaxDrift << std::endl;
    }
    if (g_pathOn)
    {
        // PATH: hops of the delivered copies, MAC attempts per IP transmission and per delivered packet
        double h1m = 0.0, h2m = 0.0;
        uint64_t h1n = 0, h2n = 0;
        std::string h1 = PathHist(g_pathHop1, h1m, h1n), h2 = PathHist(g_pathHop2, h2m, h2n);
        uint64_t ip1 = g_dataTx - g_warmDataTx, ip2 = g_upTx - g_warmUpTx;
        uint64_t ph1 = g_phyData1 - g_warmPhyData1, ph2 = g_phyData2 - g_warmPhyData2;
        uint64_t rx1 = lots ? g_agRx1 : rx;
        std::cout << "# PATH topology=" << topology << (chain ? " chainH=" + std::to_string(chainH) : std::string())
                  << " hop1Mean=" << h1m << " hop1N=" << h1n << " hop1Hist=" << h1
                  << " hop2Mean=" << h2m << " hop2N=" << h2n << " hop2Hist=" << h2
                  << " ipTx1=" << ip1 << " phyTx1=" << ph1 << " macTxPerIpTx1=" << (ip1 ? double(ph1) / ip1 : 0.0)
                  << " macTxPerRx1=" << (rx1 ? double(ph1) / rx1 : 0.0) << " ipTxPerRx1=" << (rx1 ? double(ip1) / rx1 : 0.0)
                  << " ipTx2=" << ip2 << " phyTx2=" << ph2 << " macTxPerIpTx2=" << (ip2 ? double(ph2) / ip2 : 0.0)
                  << " ttlDrop1=" << g_ttlDrop1 - g_warmTtlDrop1 << " ttlDrop2=" << g_ttlDrop2 - g_warmTtlDrop2
                  << std::endl;
    }
    std::cout << proto << "," << nUav << "," << vmax << "," << rate << "," << run << "," << tx << ","
              << rx << "," << pdr << "," << delayMs << "," << thr << "," << ctrl << "," << nrl
              << "," << g_nDepleted << ","
              << (g_firstDepletion < 0 ? simTime : g_firstDepletion) // 14 fields
              << std::endl;

    Simulator::Destroy();
    return 0;
}

#endif // PMQMSA_CORE_H
