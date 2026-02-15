// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
// SPDX-License-Identifier: GPL-2.0-only

#include <fstream>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <iomanip>
#include <algorithm>  // sort, remove_if
#include <cmath>      // std::isfinite

#include "ns3/antenna-module.h"
#include "ns3/applications-module.h"
#include "ns3/buildings-module.h"
#include "ns3/config-store-module.h"
#include "ns3/core-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/internet-apps-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/nr-module.h"
#include "ns3/point-to-point-module.h"

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("CttcNrDemo");

// ---------- FCD helpers ----------
struct FcdRow
{
  double t;
  std::string id;
  double x;
  double y;
};

std::vector<FcdRow> LoadFcd(const std::string& path)
{
  std::vector<FcdRow> rows;
  std::ifstream in(path);
  if (!in.is_open())
  {
    NS_ABORT_MSG("Cannot open FCD file: " << path);
  }
  std::string line; // header: time,id,x,y
  std::getline(in, line);
  while (std::getline(in, line))
  {
    if (line.empty()) continue;
    std::stringstream ss(line);
    FcdRow r; char comma;
    ss >> r.t >> comma >> r.id >> comma >> r.x >> comma >> r.y;
    rows.push_back(r);
  }
  return rows;
}

// Extract base ID: "pf_5.1" -> "pf_5", "pf_0.0" -> "pf_0"
static std::string BaseId(const std::string& s)
{
  auto pos = s.find('.');
  return pos == std::string::npos ? s : s.substr(0, pos);
}

// Pick the first N unique base IDs
static std::vector<std::string> PickFirstNUniqueBaseIds(const std::vector<FcdRow>& fcd, uint32_t N)
{
  std::vector<std::string> chosen;
  std::unordered_set<std::string> seen;
  for (const auto& r : fcd)
  {
    std::string b = BaseId(r.id);
    if (!seen.count(b))
    {
      seen.insert(b);
      chosen.push_back(b);
      if (chosen.size() == N) break;
    }
  }
  return chosen;
}

// ---------- main ----------
int main(int argc, char* argv[])
{
  // Scenario parameters
  uint16_t gNbNum = 1;
  uint16_t ueNumPergNb = 2;
  bool logging = false;
  bool doubleOperationalBand = true;

  // Traffic parameters
  uint32_t udpPacketSizeULL = 100;   // risk-alert/low-latency
  uint32_t udpPacketSizeBe  = 1252;  // voice/best-effort
  uint32_t lambdaULL        = 10000; // packets/s for low-latency
  uint32_t lambdaBe         = 10000;

  // Simulation parameters
  Time simTime = Seconds(300);
  Time udpAppStartTime = Seconds(1);

  // NR parameters
  uint16_t numerologyBwp1 = 4;
  double   centralFrequencyBand1 = 28e9;
  double   bandwidthBand1 = 50e6;
  uint16_t numerologyBwp2 = 2;
  double   centralFrequencyBand2 = 28.2e9;
  double   bandwidthBand2 = 50e6;
  double   totalTxPower = 35;

  // Output
  std::string simTag = "default";
  std::string outputDir = "./";

  // FCD path + AI-xApp toggle
  std::string fcdPath = "ped_mobility_ns3.csv";
  bool enableAiXapp = true;

  // CLI
  CommandLine cmd(__FILE__);
  cmd.AddValue("gNbNum", "Number of gNBs", gNbNum);
  cmd.AddValue("ueNumPergNb", "Number of UEs per gNB", ueNumPergNb);
  cmd.AddValue("logging", "Enable logging", logging);
  cmd.AddValue("doubleOperationalBand", "Use two operational bands (two BWPs)", doubleOperationalBand);
  cmd.AddValue("packetSizeUll", "Packet size (bytes) for low-latency traffic", udpPacketSizeULL);
  cmd.AddValue("packetSizeBe", "Packet size (bytes) for best-effort/voice", udpPacketSizeBe);
  cmd.AddValue("lambdaUll", "Packets/s for low-latency (risk alerts)", lambdaULL);
  cmd.AddValue("lambdaBe", "Packets/s for best-effort/voice", lambdaBe);
  cmd.AddValue("simTime", "Simulation time", simTime);
  cmd.AddValue("numerologyBwp1", "Numerology for BWP 1", numerologyBwp1);
  cmd.AddValue("centralFrequencyBand1", "Center frequency band 1 (Hz)", centralFrequencyBand1);
  cmd.AddValue("bandwidthBand1", "Bandwidth band 1 (Hz)", bandwidthBand1);
  cmd.AddValue("numerologyBwp2", "Numerology for BWP 2", numerologyBwp2);
  cmd.AddValue("centralFrequencyBand2", "Center frequency band 2 (Hz)", centralFrequencyBand2);
  cmd.AddValue("bandwidthBand2", "Bandwidth band 2 (Hz)", bandwidthBand2);
  cmd.AddValue("totalTxPower", "Total Tx power (dBm)", totalTxPower);
  cmd.AddValue("simTag", "Output filename tag", simTag);
  cmd.AddValue("outputDir", "Output directory", outputDir);
  cmd.AddValue("fcdPath", "Path to FCD CSV (time,id,x,y)", fcdPath);
  cmd.AddValue("enableAiXapp", "Enable AI-xApp risk prioritization", enableAiXapp);
  cmd.Parse(argc, argv);

  // Frequency range checks
  NS_ABORT_IF(centralFrequencyBand1 < 0.5e9 || centralFrequencyBand1 > 100e9);
  NS_ABORT_IF(centralFrequencyBand2 < 0.5e9 || centralFrequencyBand2 > 100e9);

  if (logging)
  {
    LogComponentEnable("UdpClient", LOG_LEVEL_INFO);
    LogComponentEnable("UdpServer", LOG_LEVEL_INFO);
    LogComponentEnable("NrPdcp", LOG_LEVEL_INFO);
  }

  // Global defaults
  Config::SetDefault("ns3::NrRlcUm::MaxTxBufferSize", UintegerValue(999999999));

  // Grid scenario (we’ll override UEs mobility with FCD waypoints)
  int64_t randomStream = 1;
  GridScenarioHelper gridScenario;
  gridScenario.SetRows(1);
  gridScenario.SetColumns(gNbNum);
  gridScenario.SetHorizontalBsDistance(10.0);
  gridScenario.SetVerticalBsDistance(10.0);
  gridScenario.SetBsHeight(10);
  gridScenario.SetUtHeight(1.5);
  gridScenario.SetSectorization(GridScenarioHelper::SINGLE);
  gridScenario.SetBsNumber(gNbNum);
  gridScenario.SetUtNumber(ueNumPergNb * gNbNum);
  gridScenario.SetScenarioHeight(3);
  gridScenario.SetScenarioLength(3);
  randomStream += gridScenario.AssignStreams(randomStream);
  gridScenario.CreateScenario();

  // Split UEs into two groups (low-latency vs. voice)
  NodeContainer ueLowLatContainer;
  NodeContainer ueVoiceContainer;
  for (uint32_t j = 0; j < gridScenario.GetUserTerminals().GetN(); ++j)
  {
    Ptr<Node> ue = gridScenario.GetUserTerminals().Get(j);
    if (j % 2 == 0) ueLowLatContainer.Add(ue);
    else            ueVoiceContainer.Add(ue);
  }

  // ---------- FCD mobility: robust grouping + sorting ----------
  auto fcd = LoadFcd(fcdPath);

  // Select N unique base IDs to match N UEs
  uint32_t nUe = gridScenario.GetUserTerminals().GetN();
  auto chosen = PickFirstNUniqueBaseIds(fcd, nUe);
  if (chosen.size() < nUe) {
    NS_LOG_WARN("FCD has fewer unique IDs than UEs; some UEs keep grid positions.");
  }

  // Map baseId -> UE node (first N UEs)
  std::unordered_map<std::string, Ptr<Node>> idToNode;
  for (uint32_t i = 0; i < chosen.size(); ++i) {
    idToNode[chosen[i]] = gridScenario.GetUserTerminals().Get(i);
  }

  // Build per-ID vectors then sort
  std::unordered_map<std::string, std::vector<FcdRow>> perId;
  perId.reserve(chosen.size());
  for (const auto& r : fcd) {
    std::string b = BaseId(r.id);
    if (idToNode.find(b) != idToNode.end()) {
      if (!std::isfinite(r.t) || !std::isfinite(r.x) || !std::isfinite(r.y) || r.t < 0) continue;
      perId[b].push_back(r);
    }
  }

  // Install WaypointMobilityModel on mapped UEs
  for (auto& kv : idToNode) {
    Ptr<WaypointMobilityModel> wp = CreateObject<WaypointMobilityModel>();
    kv.second->AggregateObject(wp);
  }

  // Add sorted, strictly increasing waypoints per ID
  double Tsim = simTime.GetSeconds();
  for (auto& kv : perId) {
    const std::string& b = kv.first;
    auto& rows = kv.second;

    std::sort(rows.begin(), rows.end(),
              [](const FcdRow& a, const FcdRow& b){ return a.t < b.t; });

    // Clamp to sim time (optional)
    rows.erase(std::remove_if(rows.begin(), rows.end(),
                 [Tsim](const FcdRow& r){ return r.t > Tsim; }),
               rows.end());

    Ptr<WaypointMobilityModel> wp = idToNode[b]->GetObject<WaypointMobilityModel>();
    if (!wp) continue;

    // If first time > 0, anchor device at t=0 to the first position
    if (!rows.empty() && rows.front().t > 0.0) {
      wp->AddWaypoint(Waypoint(Seconds(0.0), Vector(rows.front().x, rows.front().y, 1.5)));
    }

    double lastT = -1.0;
    for (const auto& r : rows) {
      if (r.t <= lastT) continue; // strictly increasing
      wp->AddWaypoint(Waypoint(Seconds(r.t), Vector(r.x, r.y, 1.5)));
      lastT = r.t;
    }
  }
  // ---------- End FCD mobility ----------

  NS_LOG_INFO("Creating " << gridScenario.GetUserTerminals().GetN() << " UEs and "
                          << gridScenario.GetBaseStations().GetN() << " gNBs");

  // ---------- NR helpers ----------
  Ptr<NrPointToPointEpcHelper> nrEpcHelper = CreateObject<NrPointToPointEpcHelper>();
  Ptr<IdealBeamformingHelper> idealBeamformingHelper = CreateObject<IdealBeamformingHelper>();
  Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
  nrHelper->SetBeamformingHelper(idealBeamformingHelper);
  nrHelper->SetEpcHelper(nrEpcHelper);

  BandwidthPartInfoPtrVector allBwps;
  CcBwpCreator ccBwpCreator;
  const uint8_t numCcPerBand = 1;

  CcBwpCreator::SimpleOperationBandConf bandConf1(centralFrequencyBand1, bandwidthBand1, numCcPerBand);
  OperationBandInfo band1 = ccBwpCreator.CreateOperationBandContiguousCc(bandConf1);

  CcBwpCreator::SimpleOperationBandConf bandConf2(centralFrequencyBand2, bandwidthBand2, numCcPerBand);
  OperationBandInfo band2 = ccBwpCreator.CreateOperationBandContiguousCc(bandConf2);

  double x = std::pow(10.0, totalTxPower / 10.0);
  double totalBandwidth = bandwidthBand1;

  Ptr<NrChannelHelper> channelHelper = CreateObject<NrChannelHelper>();
  channelHelper->ConfigureFactories("UMi", "Default", "ThreeGpp");
  channelHelper->SetChannelConditionModelAttribute("UpdatePeriod", TimeValue(MilliSeconds(0)));
  channelHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));

  if (doubleOperationalBand)
  {
    channelHelper->AssignChannelsToBands({band1, band2});
    totalBandwidth += bandwidthBand2;
    allBwps = CcBwpCreator::GetAllBwps({band1, band2});
  }
  else
  {
    channelHelper->AssignChannelsToBands({band1});
    allBwps = CcBwpCreator::GetAllBwps({band1});
  }

  Packet::EnableChecking();
  Packet::EnablePrinting();

  idealBeamformingHelper->SetAttribute("BeamformingMethod",
                                       TypeIdValue(DirectPathBeamforming::GetTypeId()));
  nrEpcHelper->SetAttribute("S1uLinkDelay", TimeValue(MilliSeconds(0)));

  nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(2));
  nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(4));
  nrHelper->SetUeAntennaAttribute("AntennaElement",
                                  PointerValue(CreateObject<IsotropicAntennaModel>()));
  nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(4));
  nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(8));
  nrHelper->SetGnbAntennaAttribute("AntennaElement",
                                   PointerValue(CreateObject<IsotropicAntennaModel>()));

  uint32_t bwpIdForLowLat = 0;
  uint32_t bwpIdForVoice  = 0;
  if (doubleOperationalBand)
  {
    bwpIdForVoice  = 1;
    bwpIdForLowLat = 0;
  }

  nrHelper->SetGnbBwpManagerAlgorithmAttribute("NGBR_LOW_LAT_EMBB", UintegerValue(bwpIdForLowLat));
  nrHelper->SetGnbBwpManagerAlgorithmAttribute("GBR_CONV_VOICE",   UintegerValue(bwpIdForVoice));
  nrHelper->SetUeBwpManagerAlgorithmAttribute("NGBR_LOW_LAT_EMBB", UintegerValue(bwpIdForLowLat));
  nrHelper->SetUeBwpManagerAlgorithmAttribute("GBR_CONV_VOICE",    UintegerValue(bwpIdForVoice));

  // ---------- Install devices ----------
  NetDeviceContainer gnbNetDev =
      nrHelper->InstallGnbDevice(gridScenario.GetBaseStations(), allBwps);
  NetDeviceContainer ueLowLatNetDev = nrHelper->InstallUeDevice(ueLowLatContainer, allBwps);
  NetDeviceContainer ueVoiceNetDev  = nrHelper->InstallUeDevice(ueVoiceContainer, allBwps);

  randomStream += nrHelper->AssignStreams(gnbNetDev, randomStream);
  randomStream += nrHelper->AssignStreams(ueLowLatNetDev, randomStream);
  randomStream += nrHelper->AssignStreams(ueVoiceNetDev,  randomStream);

  // Per-BWP settings
  nrHelper->GetGnbPhy(gnbNetDev.Get(0), 0)
      ->SetAttribute("Numerology", UintegerValue(numerologyBwp1));
  nrHelper->GetGnbPhy(gnbNetDev.Get(0), 0)
      ->SetAttribute("TxPower", DoubleValue(10 * std::log10((bandwidthBand1 / totalBandwidth) * x)));

  if (doubleOperationalBand)
  {
    nrHelper->GetGnbPhy(gnbNetDev.Get(0), 1)
        ->SetAttribute("Numerology", UintegerValue(numerologyBwp2));
    nrHelper->GetGnbPhy(gnbNetDev.Get(0), 1)
        ->SetTxPower(10 * std::log10((bandwidthBand2 / totalBandwidth) * x));
  }

  // ---------- Internet / EPC ----------
  auto [remoteHost, remoteHostIpv4Address] =
      nrEpcHelper->SetupRemoteHost("100Gb/s", 2500, Seconds(0.000));

  InternetStackHelper internet;
  internet.Install(gridScenario.GetUserTerminals());

  Ipv4InterfaceContainer ueLowLatIpIface =
      nrEpcHelper->AssignUeIpv4Address(NetDeviceContainer(ueLowLatNetDev));
  Ipv4InterfaceContainer ueVoiceIpIface =
      nrEpcHelper->AssignUeIpv4Address(NetDeviceContainer(ueVoiceNetDev));

  nrHelper->AttachToClosestGnb(ueLowLatNetDev, gnbNetDev);
  nrHelper->AttachToClosestGnb(ueVoiceNetDev,  gnbNetDev);

  // ---------- Traffic (risk alerts vs. voice) ----------
  uint16_t dlPortLowLat = 1234;
  uint16_t dlPortVoice  = 1235;

  ApplicationContainer serverApps;
  UdpServerHelper dlPacketSinkLowLat(dlPortLowLat);
  UdpServerHelper dlPacketSinkVoice (dlPortVoice);
  serverApps.Add(dlPacketSinkLowLat.Install(ueLowLatContainer));
  serverApps.Add(dlPacketSinkVoice .Install(ueVoiceContainer));

  // AI-xApp prioritization: raise risk-alert rate when enabled
if (enableAiXapp)
{
    lambdaULL = std::max<uint32_t>(lambdaULL, 1000);  // risk-alert boost
    // Optional: print to log
    NS_LOG_INFO("AI-xApp enabled: lambdaULL = " << lambdaULL);
}

  UdpClientHelper dlClientLowLat;
  dlClientLowLat.SetAttribute("MaxPackets", UintegerValue(0xFFFFFFFF));
  dlClientLowLat.SetAttribute("PacketSize", UintegerValue(udpPacketSizeULL));
  dlClientLowLat.SetAttribute("Interval",  TimeValue(Seconds(1.0 / lambdaULL)));

  UdpClientHelper dlClientVoice;
  dlClientVoice.SetAttribute("MaxPackets", UintegerValue(0xFFFFFFFF));
  dlClientVoice.SetAttribute("PacketSize", UintegerValue(udpPacketSizeBe));
  dlClientVoice.SetAttribute("Interval",  TimeValue(Seconds(1.0 / lambdaBe)));

  NrEpsBearer lowLatBearer(NrEpsBearer::NGBR_LOW_LAT_EMBB);
  Ptr<NrEpcTft> lowLatTft = Create<NrEpcTft>();
  NrEpcTft::PacketFilter dlpfLowLat;
  dlpfLowLat.localPortStart = dlPortLowLat;
  dlpfLowLat.localPortEnd   = dlPortLowLat;
  lowLatTft->Add(dlpfLowLat);

  NrEpsBearer voiceBearer(NrEpsBearer::GBR_CONV_VOICE);
  Ptr<NrEpcTft> voiceTft = Create<NrEpcTft>();
  NrEpcTft::PacketFilter dlpfVoice;
  dlpfVoice.localPortStart = dlPortVoice;
  dlpfVoice.localPortEnd   = dlPortVoice;
  voiceTft->Add(dlpfVoice);

  ApplicationContainer clientApps;
  // Install low-latency clients on remote host targeting UE sinks
  for (uint32_t i = 0; i < ueLowLatContainer.GetN(); ++i)
  {
    Ptr<Node> ue = ueLowLatContainer.Get(i);
    Ptr<NetDevice> ueDevice = ueLowLatNetDev.Get(i);
    Ipv4Address ueAddr = ueLowLatIpIface.GetAddress(i);
    dlClientLowLat.SetAttribute("Remote", AddressValue(InetSocketAddress(ueAddr, dlPortLowLat)));
    clientApps.Add(dlClientLowLat.Install(remoteHost));
    nrHelper->ActivateDedicatedEpsBearer(ueDevice, lowLatBearer, lowLatTft);
  }
  // Install voice clients
  for (uint32_t i = 0; i < ueVoiceContainer.GetN(); ++i)
  {
    Ptr<Node> ue = ueVoiceContainer.Get(i);
    Ptr<NetDevice> ueDevice = ueVoiceNetDev.Get(i);
    Ipv4Address ueAddr = ueVoiceIpIface.GetAddress(i);
    dlClientVoice.SetAttribute("Remote", AddressValue(InetSocketAddress(ueAddr, dlPortVoice)));
    clientApps.Add(dlClientVoice.Install(remoteHost));
    nrHelper->ActivateDedicatedEpsBearer(ueDevice, voiceBearer, voiceTft);
  }

  serverApps.Start(udpAppStartTime);
  clientApps.Start(udpAppStartTime);
  serverApps.Stop(simTime);
  clientApps.Stop(simTime);

  // ---------- FlowMonitor ----------
  FlowMonitorHelper flowmonHelper;
  NodeContainer endpointNodes;
  endpointNodes.Add(remoteHost);
  endpointNodes.Add(gridScenario.GetUserTerminals());
  Ptr<FlowMonitor> monitor = flowmonHelper.Install(endpointNodes);
  monitor->SetAttribute("DelayBinWidth", DoubleValue(0.001));
  monitor->SetAttribute("JitterBinWidth", DoubleValue(0.001));
  monitor->SetAttribute("PacketSizeBinWidth", DoubleValue(20));

  Simulator::Stop(simTime);
  Simulator::Run();

  monitor->CheckForLostPackets();
  Ptr<Ipv4FlowClassifier> classifier =
      DynamicCast<Ipv4FlowClassifier>(flowmonHelper.GetClassifier());
  FlowMonitor::FlowStatsContainer stats = monitor->GetFlowStats();

  double averageFlowThroughput = 0.0;
  double averageFlowDelay = 0.0;

  std::ofstream outFile;
  std::string filename = outputDir + "/" + simTag;
  outFile.open(filename.c_str(), std::ofstream::out | std::ofstream::trunc);
  if (!outFile.is_open())
  {
    std::cerr << "Can't open file " << filename << std::endl;
    return 1;
  }
  outFile.setf(std::ios_base::fixed);

  double flowDuration = (simTime - udpAppStartTime).GetSeconds();
  uint64_t txPacketsAll = 0, rxPacketsAll = 0;

  for (auto it = stats.begin(); it != stats.end(); ++it)
  {
    Ipv4FlowClassifier::FiveTuple t = classifier->FindFlow(it->first);
    std::stringstream protoStream;
    protoStream << (uint16_t)t.protocol;
    if (t.protocol == 6)  protoStream.str("TCP");
    if (t.protocol == 17) protoStream.str("UDP");

    outFile << "Flow " << it->first << " (" << t.sourceAddress << ":" << t.sourcePort << " -> "
            << t.destinationAddress << ":" << t.destinationPort << ") proto " << protoStream.str()
            << "\n";
    outFile << "  Tx Packets: " << it->second.txPackets << "\n";
    outFile << "  Tx Bytes:   " << it->second.txBytes << "\n";
    outFile << "  TxOffered:  " << it->second.txBytes * 8.0 / flowDuration / 1e6 << " Mbps\n";
    outFile << "  Rx Bytes:   " << it->second.rxBytes << "\n";

    txPacketsAll += it->second.txPackets;
    rxPacketsAll += it->second.rxPackets;

    if (it->second.rxPackets > 0)
    {
      averageFlowThroughput += it->second.rxBytes * 8.0 / flowDuration / 1e6;
      averageFlowDelay      += 1000.0 * it->second.delaySum.GetSeconds() / it->second.rxPackets;

      outFile << "  Throughput: " << it->second.rxBytes * 8.0 / flowDuration / 1e6 << " Mbps\n";
      outFile << "  Mean delay: " << 1000.0 * it->second.delaySum.GetSeconds() / it->second.rxPackets
              << " ms\n";
      outFile << "  Mean jitter: " << 1000.0 * it->second.jitterSum.GetSeconds() / it->second.rxPackets
              << " ms\n";
    }
    else
    {
      outFile << "  Throughput: 0 Mbps\n";
      outFile << "  Mean delay: 0 ms\n";
      outFile << "  Mean jitter: 0 ms\n";
    }
    outFile << "  Rx Packets: " << it->second.rxPackets << "\n";
  }

  double meanFlowThroughput = averageFlowThroughput / stats.size();
  double meanFlowDelay      = averageFlowDelay      / stats.size();
  double prr = txPacketsAll ? double(rxPacketsAll) / double(txPacketsAll) : 0.0;

  outFile << "\n\n  Mean flow throughput: " << meanFlowThroughput << "\n";
  outFile << "  Mean flow delay: " << meanFlowDelay << " ms\n";
  outFile << "  PRR (rx/tx): " << std::setprecision(3) << prr << "\n";
  outFile.close();

  // Mirror summary to stdout
  std::ifstream f(filename.c_str());
  if (f.is_open())
  {
    std::cout << f.rdbuf();
  }

  Simulator::Destroy();

  // Keep CTTC's self-checks (optional)
  if (argc == 0)
  {
    double toleranceMeanFlowThroughput = 0.0001 * 56.258560;
    double toleranceMeanFlowDelay      = 0.0001 * 0.553292;

    if (meanFlowThroughput >= 56.258560 - toleranceMeanFlowThroughput &&
        meanFlowThroughput <= 56.258560 + toleranceMeanFlowThroughput &&
        meanFlowDelay      >= 0.553292 - toleranceMeanFlowDelay &&
        meanFlowDelay      <= 0.553292 + toleranceMeanFlowDelay)
    {
      return EXIT_SUCCESS;
    }
    else
    {
      return EXIT_FAILURE;
    }
  }
  else if (argc == 1 and ueNumPergNb == 9)
  {
    double toleranceMeanFlowThroughput = 0.0001 * 47.858536;
    double toleranceMeanFlowDelay      = 0.0001 * 10.504189;

    if (meanFlowThroughput >= 47.858536 - toleranceMeanFlowThroughput &&
        meanFlowThroughput <= 47.858536 + toleranceMeanFlowThroughput &&
        meanFlowDelay      >= 10.504189 - toleranceMeanFlowDelay &&
        meanFlowDelay      <= 10.504189 + toleranceMeanFlowDelay)
    {
      return EXIT_SUCCESS;
    }
    else
    {
      return EXIT_FAILURE;
    }
  }
  else
  {
    return EXIT_SUCCESS;
  }
}


