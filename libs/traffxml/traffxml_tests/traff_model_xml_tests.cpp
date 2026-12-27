#include "testing/testing.hpp"

#include "traffxml/traff_model.hpp"
#include "traffxml/traff_model_xml.hpp"
#include "traffxml/traff_source.hpp"

#include "traffic/speed_groups.hpp"

#include "platform/platform.hpp"

#include <pugixml.hpp>

#include <optional>
#include <string>
#include <vector>

namespace traff_model_xml_tests
{
using namespace traffxml;
using traffic::SpeedGroup;

// The sample feeds which come with the TraFF code (data/test_data/traff), with their number of messages.
std::vector<std::pair<std::string, size_t>> const kSampleFeeds = {
    {"DE-A10-Werder-GrossKreutz.xml", 1},
    {"DE-A115-PotsdamDrewitz-Nuthetal.xml", 1},
    {"DE-B2R-LerchenauerStrasse-Petueltunnel.xml", 1},
    {"DE-B2R-SendlingSued-Passauerstrasse.xml", 1},
    {"DE-GM4-UrbanDualCarriagewayEndpoint.xml", 1},
    {"DE-RoundaboutEndpoint.xml", 4},
    {"LT-A5-Kaunas-Eastbound.xml", 1},
};

TraffFeed LoadFeed(std::string const & name)
{
  pugi::xml_document document;
  auto const path = GetPlatform().TestsDataPathForFile("test_data/traff/" + name);
  TEST(document.load_file(path.c_str()), (path));
  TraffFeed feed;
  TEST(ParseTraff(document, std::nullopt /* dataSource */, feed), (name));
  return feed;
}

UNIT_TEST(Traff_ParseSampleFeeds)
{
  for (auto const & [name, count] : kSampleFeeds)
  {
    TraffFeed const feed = LoadFeed(name);
    TEST_EQUAL(feed.size(), count, (name));
    for (auto const & message : feed)
    {
      TEST(!message.m_id.empty(), (name));
      TEST(!message.m_cancellation, (name, message.m_id));
      TEST(message.m_location, (name, message.m_id));
      TEST(message.m_location->m_from || message.m_location->m_at, (name, message.m_id));
      TEST(message.m_location->m_to || message.m_location->m_at, (name, message.m_id));
      TEST(!message.m_events.empty(), (name, message.m_id));
      for (auto const & event : message.m_events)
      {
        TEST_NOT_EQUAL(event.m_class, EventClass::Invalid, (name, message.m_id));
        TEST_NOT_EQUAL(event.m_type, EventType::Invalid, (name, message.m_id));
      }
      // All sample messages have a traffic impact: congestion, closures or roadworks.
      TEST(message.GetTrafficImpact(), (name, message.m_id));
    }
  }
}

UNIT_TEST(Traff_ParseCongestionMessage)
{
  TraffFeed const feed = LoadFeed("DE-A10-Werder-GrossKreutz.xml");
  TEST_EQUAL(feed.size(), 1, ());
  TraffMessage const & message = feed.front();
  TEST_EQUAL(message.m_id, "tmc:d.1.7:d.1.10209.n.1", ());
  TEST(!message.m_startTime && !message.m_endTime, ());
  TEST(!message.GetCondition(), ());

  TraffLocation const & location = *message.m_location;
  TEST_EQUAL(location.m_directionality, Directionality::OneDirection, ());
  TEST(location.m_fuzziness == Fuzziness::LowRes, ());
  TEST(location.m_roadClass == RoadClass::Motorway, ());
  TEST_EQUAL(location.m_roadRef, std::optional<std::string>("A10"), ());
  TEST_EQUAL(location.m_roadName, std::optional<std::string>("Westlicher Berliner Ring"), ());
  TEST_EQUAL(location.m_from->m_junctionName, std::optional<std::string>("Werder"), ());
  TEST_EQUAL(location.m_from->m_junctionRef, std::optional<std::string>("21"), ());
  TEST_ALMOST_EQUAL_ABS(location.m_from->m_coordinates.m_lat, 52.334801, 1e-6, ());
  TEST_ALMOST_EQUAL_ABS(location.m_from->m_coordinates.m_lon, 12.814650, 1e-6, ());
  TEST_ALMOST_EQUAL_ABS(location.m_to->m_coordinates.m_lat, 52.393700, 1e-6, ());
  TEST_ALMOST_EQUAL_ABS(location.m_to->m_coordinates.m_lon, 12.835000, 1e-6, ());

  TEST_EQUAL(message.m_events.size(), 1, ());
  TEST_EQUAL(message.m_events[0].m_class, EventClass::Congestion, ());
  TEST_EQUAL(message.m_events[0].m_type, EventType::CongestionStationaryTraffic, ());
  auto const impact = message.GetTrafficImpact();
  TEST(impact, ());
  TEST_EQUAL(impact->m_speedGroup, SpeedGroup::G1, ());
}

UNIT_TEST(Traff_ParseClosureMessages)
{
  TraffFeed const feed = LoadFeed("DE-RoundaboutEndpoint.xml");
  TEST_EQUAL(feed.size(), 4, ());
  for (auto const & message : feed)
  {
    TEST_EQUAL(
        message.m_location->m_directionality,
        message.m_id == "tmc:d.1.12:d.1.56576.n.9,11" ? Directionality::OneDirection : Directionality::BothDirections,
        (message.m_id));
    auto const impact = message.GetTrafficImpact();
    TEST(impact, (message.m_id));
    // All four are closures. Note that the branch's event table also maps RESTRICTION_CLOSED_AHEAD (the
    // third message) to TempBlock.
    TEST_EQUAL(impact->m_speedGroup, SpeedGroup::TempBlock, (message.m_id));
  }
}

UNIT_TEST(Traff_XmlRoundTrip)
{
  for (auto const & [name, count] : kSampleFeeds)
  {
    TraffFeed const feed = LoadFeed(name);

    pugi::xml_document document;
    GenerateTraff(feed, document);
    TraffFeed reparsed;
    TEST(ParseTraff(document, std::nullopt /* dataSource */, reparsed), (name));

    TEST_EQUAL(reparsed.size(), feed.size(), (name));
    for (size_t i = 0; i < feed.size() && i < reparsed.size(); ++i)
    {
      TEST_EQUAL(reparsed[i].m_id, feed[i].m_id, (name));
      TEST(reparsed[i].m_location == feed[i].m_location, (name, feed[i].m_id));
      TEST_EQUAL(reparsed[i].m_events.size(), feed[i].m_events.size(), (name, feed[i].m_id));
      TEST(reparsed[i].GetTrafficImpact() == feed[i].GetTrafficImpact(), (name, feed[i].m_id));
      TEST(reparsed[i].m_expirationTime == feed[i].m_expirationTime, (name, feed[i].m_id));
    }
  }
}

UNIT_TEST(Traff_ParseNonTraffGivesNoMessages)
{
  // An error page from a misconfigured server must not produce messages. (ParseTraff() treats any document
  // without message elements as an empty feed.)
  pugi::xml_document document;
  TEST(document.load_string("<html><body>Not a feed</body></html>"), ());
  TraffFeed feed;
  ParseTraff(document, std::nullopt /* dataSource */, feed);
  TEST(feed.empty(), ());
}
// Shortcut: only https:// traffic servers are accepted.
UNIT_TEST(Traff_ValidServerUrl)
{
  TEST(IsValidTraffServerUrl("https://traffic.example.org"), ());
  TEST(IsValidTraffServerUrl("HTTPS://traffic.example.org/traff"), ());
  TEST(!IsValidTraffServerUrl(""), ());
  TEST(!IsValidTraffServerUrl("https://"), ());
  TEST(!IsValidTraffServerUrl("https:///path"), ());
  TEST(!IsValidTraffServerUrl("http://traffic.example.org"), ());
  TEST(!IsValidTraffServerUrl("ftp://traffic.example.org"), ());
  TEST(!IsValidTraffServerUrl("traffic.example.org"), ());
  TEST(!IsValidTraffServerUrl("https://traffic.example.org/a b"), ());
  TEST(!IsValidTraffServerUrl("https://x\"; rm -rf ~; \""), ());
  TEST(IsValidTraffServerUrl("https://traffic.example.org:8443/traff?region=nl,be&x=1") == false, ());
  TEST(IsValidTraffServerUrl("https://traffic.example.org:8443/traff?region=nl,be"), ());
  TEST(IsValidTraffServerUrl("https://[2001:db8::1]/traff"), ());
  for (char const * bad :
       {"https://a\"b", "https://a&b", "https://a%20b", "https://a^b", "https://a|b", "https://a<b", "https://a>b",
        "https://a`b`", "https://a$(b)", "https://a;b", "https://a'b", "https://a\\b", "https://a!b", "https://a\tb"})
    TEST(!IsValidTraffServerUrl(bad), (bad));
}
}  // namespace traff_model_xml_tests
