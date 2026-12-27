/*
 * FANET Mobility-Aware OLSR Simulation (Standard OLSR vs. 3D LET-Filtered OLSR)
 *
 * Inspired by Gangopadhyay & Jain, IEEE TVT, vol. 72, no. 9, Sept. 2023.
 * Two modes only:
 *   - "standard": unmodified stock ns3::olsr::RoutingProtocol
 *   - "let":      standard OLSR + 3D Link Expiration Time (LET) filtering in MPR selection
 */

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/olsr-helper.h"
#include "ns3/olsr-routing-protocol.h"
#include "ns3/wifi-module.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <queue>
#include <sstream>
#include <string>
#include <vector>

using namespace ns3;

namespace
{

struct ConnectivityStats
{
    uint64_t samples = 0;
    double degreeSum = 0.0;
    double twoHopNodeRatioSum = 0.0;
    double avgTwoHopCountSum = 0.0;
    double flowConnectedRatioSum = 0.0;
    double avgSpeedSum = 0.0;
};

void
SampleTopology(NodeContainer nodes,
               const std::vector<std::pair<uint32_t, uint32_t>>& flowPairs,
               double txRange,
               ConnectivityStats* stats,
               double sampleInterval,
               double stopTime)
{
    const uint32_t n = nodes.GetN();
    std::vector<Vector> pos(n);
    double speedSum = 0.0;

    for (uint32_t i = 0; i < n; ++i)
    {
        Ptr<MobilityModel> mob = nodes.Get(i)->GetObject<MobilityModel>();
        pos[i] = mob->GetPosition();
        Vector v = mob->GetVelocity();
        speedSum += std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    }

    std::vector<std::vector<uint32_t>> adj(n);
    const double r2 = txRange * txRange;
    for (uint32_t i = 0; i < n; ++i)
    {
        for (uint32_t j = i + 1; j < n; ++j)
        {
            const double dx = pos[i].x - pos[j].x;
            const double dy = pos[i].y - pos[j].y;
            const double dz = pos[i].z - pos[j].z;
            if (dx * dx + dy * dy + dz * dz <= r2)
            {
                adj[i].push_back(j);
                adj[j].push_back(i);
            }
        }
    }

    double degSum = 0.0;
    uint32_t nodesWithTwoHop = 0;
    double twoHopCountSum = 0.0;

    for (uint32_t i = 0; i < n; ++i)
    {
        degSum += static_cast<double>(adj[i].size());
        std::vector<bool> isOneHop(n, false);
        isOneHop[i] = true;
        for (uint32_t u : adj[i])
        {
            isOneHop[u] = true;
        }
        std::vector<bool> isTwoHop(n, false);
        uint32_t twoHopCount = 0;
        for (uint32_t u : adj[i])
        {
            for (uint32_t w : adj[u])
            {
                if (!isOneHop[w] && !isTwoHop[w])
                {
                    isTwoHop[w] = true;
                    twoHopCount++;
                }
            }
        }
        if (twoHopCount > 0)
        {
            nodesWithTwoHop++;
        }
        twoHopCountSum += static_cast<double>(twoHopCount);
    }

    // Check physical multi-hop connectivity between active flow source/destination pairs
    uint32_t connectedFlows = 0;
    for (const auto& fp : flowPairs)
    {
        std::vector<bool> vis(n, false);
        std::queue<uint32_t> q;
        vis[fp.first] = true;
        q.push(fp.first);
        while (!q.empty())
        {
            uint32_t u = q.front();
            q.pop();
            if (u == fp.second)
            {
                connectedFlows++;
                break;
            }
            for (uint32_t w : adj[u])
            {
                if (!vis[w])
                {
                    vis[w] = true;
                    q.push(w);
                }
            }
        }
    }

    stats->samples++;
    stats->degreeSum += degSum / n;
    stats->twoHopNodeRatioSum += static_cast<double>(nodesWithTwoHop) / n;
    stats->avgTwoHopCountSum += twoHopCountSum / n;
    stats->flowConnectedRatioSum +=
        flowPairs.empty() ? 0.0 : static_cast<double>(connectedFlows) / flowPairs.size();
    stats->avgSpeedSum += speedSum / n;

    if (Simulator::Now().GetSeconds() + sampleInterval <= stopTime + 1e-6)
    {
        Simulator::Schedule(Seconds(sampleInterval),
                            &SampleTopology,
                            nodes,
                            flowPairs,
                            txRange,
                            stats,
                            sampleInterval,
                            stopTime);
    }
}

uint64_t g_appTxPackets = 0;

void
AppTxCallback(Ptr<const Packet>)
{
    g_appTxPackets++;
}

} // namespace

int
main(int argc, char* argv[])
{
    std::string mode = "standard";
    uint32_t nNodes = 30;
    double speed = 20.0;
    double letThreshold = 5.0;
    uint32_t seed = 1;
    double simTime = 500.0;
    double warmupTime = 20.0;
    double drainTime = 10.0;
    double areaX = 3000.0;
    double areaY = 3000.0;
    double areaZ = 3000.0;
    double txRange = 500.0;
    uint32_t nFlows = 5;
    uint32_t packetSize = 512;
    double pktInterval = 0.25; // 4 pkt/s -> 16.384 kbps per flow
    double helloInterval = 2.0;
    double tcInterval = 5.0;
    bool printHeader = false;

    CommandLine cmd(__FILE__);
    cmd.AddValue("mode", "Routing mode: standard or let", mode);
    cmd.AddValue("nNodes", "Number of UAV nodes", nNodes);
    cmd.AddValue("speed", "Mean UAV speed (m/s)", speed);
    cmd.AddValue("letThreshold", "Minimum LET threshold (s) for let mode", letThreshold);
    cmd.AddValue("seed", "RNG run number for paired trials", seed);
    cmd.AddValue("simTime", "Total simulation duration (s)", simTime);
    cmd.AddValue("warmupTime", "Traffic start time (s)", warmupTime);
    cmd.AddValue("drainTime", "Traffic drain window before simTime (s)", drainTime);
    cmd.AddValue("areaX", "Simulation area X dimension (m)", areaX);
    cmd.AddValue("areaY", "Simulation area Y dimension (m)", areaY);
    cmd.AddValue("areaZ", "Simulation area Z dimension (m)", areaZ);
    cmd.AddValue("txRange", "Radio transmission range (m)", txRange);
    cmd.AddValue("nFlows", "Number of UDP CBR flows", nFlows);
    cmd.AddValue("packetSize", "UDP CBR payload size (bytes)", packetSize);
    cmd.AddValue("pktInterval", "CBR inter-packet interval per flow (s)", pktInterval);
    cmd.AddValue("helloInterval", "OLSR HELLO interval (s)", helloInterval);
    cmd.AddValue("tcInterval", "OLSR TC interval (s)", tcInterval);
    cmd.AddValue("printHeader", "Print CSV header line before data row", printHeader);
    cmd.Parse(argc, argv);

    if (mode != "standard" && mode != "let")
    {
        NS_FATAL_ERROR("Invalid --mode '" << mode << "'. Expected 'standard' or 'let'.");
    }
    const bool enableLet = (mode == "let");

    RngSeedManager::SetSeed(1);
    RngSeedManager::SetRun(seed);
    ns3::olsr::RoutingProtocol::ClearMobilitySnapshots();
    g_appTxPackets = 0;

    NodeContainer nodes;
    nodes.Create(nNodes);

    // 1. IEEE 802.11b ad-hoc Wi-Fi with RangePropagationLossModel matching r = txRange
    YansWifiChannelHelper wifiChannel;
    wifiChannel.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel");
    wifiChannel.AddPropagationLoss("ns3::RangePropagationLossModel",
                                   "MaxRange",
                                   DoubleValue(txRange));

    YansWifiPhyHelper wifiPhy;
    wifiPhy.SetChannel(wifiChannel.Create());

    WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211b);
    wifi.SetRemoteStationManager("ns3::ConstantRateWifiManager",
                                 "DataMode",
                                 StringValue("DsssRate2Mbps"),
                                 "ControlMode",
                                 StringValue("DsssRate2Mbps"));

    WifiMacHelper wifiMac;
    wifiMac.SetType("ns3::AdhocWifiMac");

    NetDeviceContainer devices = wifi.Install(wifiPhy, wifiMac, nodes);

    // 2. 3D Gauss-Markov mobility bounded inside [0, areaX] x [0, areaY] x [0, areaZ]
    MobilityHelper mobility;
    std::ostringstream xStr, yStr, zStr, meanVelStr, normVelStr;
    xStr << "ns3::UniformRandomVariable[Min=0.0|Max=" << areaX << "]";
    yStr << "ns3::UniformRandomVariable[Min=0.0|Max=" << areaY << "]";
    zStr << "ns3::UniformRandomVariable[Min=0.0|Max=" << areaZ << "]";

    meanVelStr << "ns3::ConstantRandomVariable[Constant=" << speed << "]";
    const double velStd = 0.05 * speed;
    const double velVar = velStd * velStd;
    const double velBound = 0.15 * speed;
    normVelStr << "ns3::NormalRandomVariable[Mean=0.0|Variance=" << velVar
               << "|Bound=" << velBound << "]";

    mobility.SetPositionAllocator("ns3::RandomBoxPositionAllocator",
                                  "X",
                                  StringValue(xStr.str()),
                                  "Y",
                                  StringValue(yStr.str()),
                                  "Z",
                                  StringValue(zStr.str()));

    mobility.SetMobilityModel(
        "ns3::GaussMarkovMobilityModel",
        "Bounds",
        BoxValue(Box(0.0, areaX, 0.0, areaY, 0.0, areaZ)),
        "TimeStep",
        TimeValue(Seconds(1.0)),
        "Alpha",
        DoubleValue(0.85),
        "MeanVelocity",
        StringValue(meanVelStr.str()),
        "MeanDirection",
        StringValue("ns3::UniformRandomVariable[Min=0.0|Max=6.283185307]"),
        "MeanPitch",
        StringValue("ns3::UniformRandomVariable[Min=-0.2|Max=0.2]"),
        "NormalVelocity",
        StringValue(normVelStr.str()),
        "NormalDirection",
        StringValue("ns3::NormalRandomVariable[Mean=0.0|Variance=0.2|Bound=0.4]"),
        "NormalPitch",
        StringValue("ns3::NormalRandomVariable[Mean=0.0|Variance=0.05|Bound=0.25]"));
    mobility.Install(nodes);

    // 3. OLSR routing protocol (standard or LET-filtered MPR)
    OlsrHelper olsr;
    olsr.Set("HelloInterval", TimeValue(Seconds(helloInterval)));
    olsr.Set("TcInterval", TimeValue(Seconds(tcInterval)));
    olsr.Set("EnableLetMpr", BooleanValue(enableLet));
    olsr.Set("LetThreshold", DoubleValue(letThreshold));
    olsr.Set("TxRange", DoubleValue(txRange));

    Ipv4ListRoutingHelper listRouting;
    listRouting.Add(olsr, 10);

    InternetStackHelper internet;
    internet.SetRoutingHelper(listRouting);
    internet.Install(nodes);

    Ipv4AddressHelper ipv4;
    ipv4.SetBase("10.1.0.0", "255.255.0.0");
    Ipv4InterfaceContainer interfaces = ipv4.Assign(devices);

    // 4. UDP CBR traffic: 512-byte packets across disjoint source-destination pairs
    const uint16_t basePort = 9000;
    const uint32_t actualFlows = std::min(nFlows, nNodes / 2);
    const double trafficStop = std::max(warmupTime + 1.0, simTime - drainTime);
    const uint32_t maxPackets =
        static_cast<uint32_t>(std::floor((trafficStop - warmupTime) / pktInterval)) + 1;

    std::vector<std::pair<uint32_t, uint32_t>> flowPairs;
    for (uint32_t f = 0; f < actualFlows; ++f)
    {
        const uint32_t src = f;
        const uint32_t dst = nNodes - 1 - f;
        const uint16_t port = static_cast<uint16_t>(basePort + f);
        flowPairs.emplace_back(src, dst);

        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), port));
        ApplicationContainer sinkApp = sinkHelper.Install(nodes.Get(dst));
        sinkApp.Start(Seconds(0.0));
        sinkApp.Stop(Seconds(simTime));

        UdpClientHelper clientHelper(interfaces.GetAddress(dst), port);
        clientHelper.SetAttribute("PacketSize", UintegerValue(packetSize));
        clientHelper.SetAttribute("Interval", TimeValue(Seconds(pktInterval)));
        clientHelper.SetAttribute("MaxPackets", UintegerValue(maxPackets));
        ApplicationContainer clientApp = clientHelper.Install(nodes.Get(src));
        clientApp.Start(Seconds(warmupTime + 0.05 * f));
        clientApp.Stop(Seconds(trafficStop));

        Ptr<UdpClient> client = DynamicCast<UdpClient>(clientApp.Get(0));
        client->TraceConnectWithoutContext("Tx", MakeCallback(&AppTxCallback));
    }

    // 5. Periodic connectivity and speed sampler
    ConnectivityStats connStats;
    Simulator::Schedule(Seconds(warmupTime),
                        &SampleTopology,
                        nodes,
                        flowPairs,
                        txRange,
                        &connStats,
                        10.0,
                        trafficStop);

    // 6. FlowMonitor
    FlowMonitorHelper flowmon;
    Ptr<FlowMonitor> monitor = flowmon.InstallAll();

    Simulator::Stop(Seconds(simTime));
    Simulator::Run();

    // 7. Collect FlowMonitor data metrics (strictly excluding OLSR UDP port 698)
    monitor->CheckForLostPackets();
    Ptr<Ipv4FlowClassifier> classifier = DynamicCast<Ipv4FlowClassifier>(flowmon.GetClassifier());
    const FlowMonitor::FlowStatsContainer& flowStats = monitor->GetFlowStats();

    uint64_t fmTxPackets = 0;
    uint64_t dataRxPackets = 0;
    double totalDelaySec = 0.0;
    double firstTxTime = std::numeric_limits<double>::infinity();
    double lastRxTime = -1.0;

    for (const auto& kv : flowStats)
    {
        const Ipv4FlowClassifier::FiveTuple t = classifier->FindFlow(kv.first);
        // Exclude OLSR control packets (UDP port 698) and any non-data flows
        if (t.protocol != 17 || t.sourcePort == 698 || t.destinationPort == 698)
        {
            continue;
        }
        if (t.destinationPort < basePort || t.destinationPort >= basePort + actualFlows)
        {
            continue;
        }

        const FlowMonitor::FlowStats& st = kv.second;
        fmTxPackets += st.txPackets;
        dataRxPackets += st.rxPackets;
        totalDelaySec += st.delaySum.GetSeconds();
        if (st.txPackets > 0)
        {
            firstTxTime = std::min(firstTxTime, st.timeFirstTxPacket.GetSeconds());
        }
        if (st.rxPackets > 0)
        {
            lastRxTime = std::max(lastRxTime, st.timeLastRxPacket.GetSeconds());
        }
    }

    // 8. Collect OLSR counters from every node
    uint64_t helloTxTotal = 0;
    uint64_t tcTxTotal = 0;
    uint64_t letFilteredTotal = 0;
    uint64_t uncoveredN2Total = 0;

    for (uint32_t i = 0; i < nNodes; ++i)
    {
        Ptr<Ipv4> ip = nodes.Get(i)->GetObject<Ipv4>();
        Ptr<Ipv4ListRouting> lr = DynamicCast<Ipv4ListRouting>(ip->GetRoutingProtocol());
        for (uint32_t p = 0; p < lr->GetNRoutingProtocols(); ++p)
        {
            int16_t prio = 0;
            Ptr<ns3::olsr::RoutingProtocol> olsrProto =
                DynamicCast<ns3::olsr::RoutingProtocol>(lr->GetRoutingProtocol(p, prio));
            if (olsrProto)
            {
                helloTxTotal += olsrProto->GetHelloTxCount();
                tcTxTotal += olsrProto->GetTcTxCount();
                letFilteredTotal += olsrProto->GetLetFilteredCount();
                uncoveredN2Total += olsrProto->GetUncoveredN2Count();
            }
        }
    }

    const uint64_t dataPacketsSent = g_appTxPackets;
    const double pdr =
        (dataPacketsSent > 0) ? (100.0 * static_cast<double>(dataRxPackets) / dataPacketsSent) : 0.0;

    double throughputKbps = 0.0;
    if (dataRxPackets > 0 && std::isfinite(firstTxTime) && lastRxTime > firstTxTime)
    {
        const double durationSec = lastRxTime - firstTxTime;
        const double receivedDataBits = static_cast<double>(dataRxPackets) * packetSize * 8.0;
        throughputKbps = receivedDataBits / durationSec / 1000.0;
    }

    const double delayMs = (dataRxPackets > 0)
                               ? (1000.0 * totalDelaySec / static_cast<double>(dataRxPackets))
                               : std::numeric_limits<double>::quiet_NaN();

    const double routingOverhead =
        (dataPacketsSent > 0)
            ? (static_cast<double>(helloTxTotal + tcTxTotal) / static_cast<double>(dataPacketsSent))
            : std::numeric_limits<double>::quiet_NaN();

    const double avgDegree =
        (connStats.samples > 0) ? (connStats.degreeSum / connStats.samples) : 0.0;
    const double twoHopRatio =
        (connStats.samples > 0) ? (connStats.twoHopNodeRatioSum / connStats.samples) : 0.0;
    const double avgTwoHopCount =
        (connStats.samples > 0) ? (connStats.avgTwoHopCountSum / connStats.samples) : 0.0;
    const double flowConnRatio =
        (connStats.samples > 0) ? (connStats.flowConnectedRatioSum / connStats.samples) : 0.0;
    const double avgActualSpeed =
        (connStats.samples > 0) ? (connStats.avgSpeedSum / connStats.samples) : 0.0;

    if (printHeader)
    {
        std::cout
            << "mode,nNodes,speed,letThreshold,seed,areaX,areaY,areaZ,"
            << "pdr_pct,throughput_kbps,delay_ms,routing_overhead,"
            << "hello_tx,tc_tx,data_packets_sent,fm_tx_packets,data_packets_rx,"
            << "let_filtered_count,uncovered_n2_count,"
            << "avg_degree,two_hop_ratio,avg_two_hop_count,flow_conn_ratio,avg_actual_speed"
            << std::endl;
    }

    std::cout << mode << "," << nNodes << "," << std::fixed << std::setprecision(2) << speed << ","
              << letThreshold << "," << seed << "," << areaX << "," << areaY << "," << areaZ << ","
              << std::setprecision(6) << pdr << "," << throughputKbps << ",";
    if (std::isnan(delayMs))
    {
        std::cout << "NaN";
    }
    else
    {
        std::cout << delayMs;
    }
    std::cout << "," << routingOverhead << "," << helloTxTotal << "," << tcTxTotal << ","
              << dataPacketsSent << "," << fmTxPackets << "," << dataRxPackets << ","
              << letFilteredTotal << "," << uncoveredN2Total << "," << std::setprecision(4)
              << avgDegree << "," << twoHopRatio << "," << avgTwoHopCount << "," << flowConnRatio
              << "," << avgActualSpeed << std::endl;

    Simulator::Destroy();
    return 0;
}
