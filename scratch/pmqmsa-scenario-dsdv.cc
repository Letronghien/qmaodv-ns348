/*
 * pmqmsa-scenario-dsdv.cc -- FANET scenario for the ns-3.48 dsdv module (baseline, default
 * attributes). Control overhead = every IPv4 transmission of a DSDV update (UDP 269).
 */
#include "ns3/dsdv-module.h"

#include "pmqmsa-core.h"

static std::unique_ptr<Ipv4RoutingHelper>
MakeRouting(const std::string& proto, const AttrList& attrs)
{
    if (proto == "DSDV")
        return Make<DsdvHelper>(attrs);
    NS_FATAL_ERROR("Unknown protocol: " << proto);
    return nullptr;
}

int
main(int argc, char* argv[])
{
    return FanetMain(argc, argv, "DSDV", &MakeRouting);
}
