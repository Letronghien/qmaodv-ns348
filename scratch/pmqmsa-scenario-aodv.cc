/*
 * pmqmsa-scenario-aodv.cc -- FANET scenario for the aodv routing module.
 * the scenario body lives in pmqmsa-core.h; this file only selects the routing helper.
 */
#include "ns3/aodv-module.h"

#include "pmqmsa-core.h"

static std::unique_ptr<Ipv4RoutingHelper>
MakeRouting(const std::string& proto, const AttrList& attrs)
{
    if (proto == "AODV")
        return Make<AodvHelper>(attrs);
    NS_FATAL_ERROR("Unknown protocol: " << proto);
    return nullptr;
}

int
main(int argc, char* argv[])
{
    return FanetMain(argc, argv, "AODV", &MakeRouting);
}
