#include "testing/testing.hpp"

#include "traffxml/traff_decoder.hpp"
#include "traffxml/traff_model.hpp"
#include "traffxml/traff_model_xml.hpp"

#include "traffic/speed_groups.hpp"

#include "storage/country_info_getter.hpp"

#include "indexer/classificator_loader.hpp"
#include "indexer/data_source.hpp"

#include "platform/local_country_file.hpp"
#include "platform/platform.hpp"

#include "geometry/mercator.hpp"

#include "base/file_name_utils.hpp"
#include "base/logging.hpp"
#include "base/timer.hpp"

#include "defines.hpp"

#include <pugixml.hpp>

#include <cstdlib>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

// Decodes the sample TraFF feeds (data/test_data/traff) onto real maps.
//
// The maps are not in the repository. Put the MWMs which cover the sample locations (Germany:
// Brandenburg, Bavaria, Rhineland-Palatinate, Baden-Wurttemberg; Lithuania) in a directory and set
// TRAFFXML_TESTS_MAPS_DIR to it. Messages whose maps are missing are skipped and counted; set
// TRAFFXML_TESTS_REQUIRE_MAPS=1 to make missing maps a failure.
namespace traff_decoder_tests
{
using namespace traffxml;
using traffic::SpeedGroup;

std::vector<std::string> const kSampleFeeds = {
    "DE-A10-Werder-GrossKreutz.xml",
    "DE-A115-PotsdamDrewitz-Nuthetal.xml",
    "DE-B2R-LerchenauerStrasse-Petueltunnel.xml",
    "DE-B2R-SendlingSued-Passauerstrasse.xml",
    "DE-GM4-UrbanDualCarriagewayEndpoint.xml",
    "DE-RoundaboutEndpoint.xml",
    "LT-A5-Kaunas-Eastbound.xml",
};

// Sample feeds whose location the decoder is known to discard (see the comment in the feed): the decoded
// path is more than 3 times as long as the distance between the reference points.
std::set<std::string> const kDiscardedFeeds = {"LT-A5-Kaunas-Eastbound.xml"};

class DecoderTest
{
public:
  DecoderTest() : m_infoGetter(storage::CountryInfoReader::CreateCountryInfoGetter(GetPlatform()))
  {
    classificator::Load();
    char const * mapsDir = std::getenv("TRAFFXML_TESTS_MAPS_DIR");
    if (mapsDir && *mapsDir)
    {
      Platform::FilesList files;
      Platform::GetFilesByExt(mapsDir, DATA_FILE_EXTENSION, files);
      for (auto const & file : files)
      {
        auto localFile = platform::LocalCountryFile::MakeTemporary(base::JoinPath(mapsDir, file));
        localFile.SyncWithDisk();
        auto const result = m_dataSource.RegisterMap(localFile);
        if (result.second == MwmSet::RegResult::Success)
          m_countries.insert(localFile.GetCountryName());
      }
    }
    LOG(LINFO, ("Maps registered:", m_countries.size(), "from", mapsDir ? mapsDir : "(TRAFFXML_TESTS_MAPS_DIR unset)"));

    m_decoder = std::make_unique<DefaultTraffDecoder>(m_dataSource, [this]() -> storage::CountryInfoGetter const &
    { return *m_infoGetter; }, [](std::string const &) { return std::string(); }, m_messageCache);
  }

  bool HasMapsFor(TraffMessage const & message, std::vector<std::string> & missing) const
  {
    for (auto const & point : {message.m_location->m_from, message.m_location->m_at, message.m_location->m_to})
    {
      if (!point)
        continue;
      auto const country = m_infoGetter->GetRegionCountryId(mercator::FromLatLon(point->m_coordinates));
      if (!m_countries.contains(country))
        missing.push_back(country);
    }
    return missing.empty();
  }

  DefaultTraffDecoder & GetDecoder() { return *m_decoder; }

private:
  FrozenDataSource m_dataSource;
  std::unique_ptr<storage::CountryInfoGetter> m_infoGetter;
  std::set<std::string> m_countries;
  std::map<std::string, TraffMessage> m_messageCache;
  std::unique_ptr<DefaultTraffDecoder> m_decoder;
};

UNIT_CLASS_TEST(DecoderTest, Traff_DecodeSampleFeeds)
{
  size_t total = 0;
  size_t decoded = 0;
  size_t skipped = 0;
  size_t discarded = 0;
  double totalSec = 0.0;

  for (auto const & name : kSampleFeeds)
  {
    pugi::xml_document document;
    auto const path = GetPlatform().TestsDataPathForFile("test_data/traff/" + name);
    TEST(document.load_file(path.c_str()), (path));
    TraffFeed feed;
    TEST(ParseTraff(document, std::nullopt /* dataSource */, feed), (name));

    for (auto & message : feed)
    {
      ++total;
      std::vector<std::string> missing;
      if (!HasMapsFor(message, missing))
      {
        ++skipped;
        LOG(LWARNING, ("Skipping", name, message.m_id, ": missing maps", missing));
        continue;
      }

      base::Timer timer;
      GetDecoder().DecodeMessage(message);
      double const sec = timer.ElapsedSeconds();
      totalSec += sec;

      size_t segments = 0;
      std::map<SpeedGroup, size_t> groups;
      for (auto const & [mwmId, coloring] : message.m_decoded)
      {
        segments += coloring.size();
        for (auto const & [segment, group] : coloring)
          ++groups[group];
      }
      LOG(LINFO, ("Decoded", name, message.m_id, "in", sec, "s:", segments, "segments, speed groups", groups));

      if (kDiscardedFeeds.contains(name))
      {
        // Known decoder limitation: the decoded location overshoots, and the decoder discards it rather than
        // apply traffic to the wrong roads. Update this when the decoder learns to truncate it.
        TEST_EQUAL(segments, 0, (name, message.m_id));
        ++discarded;
        continue;
      }

      TEST_GREATER(segments, 0, (name, message.m_id));
      if (segments > 0)
        ++decoded;

      auto const impact = message.GetTrafficImpact();
      TEST(impact, (name, message.m_id));
      // Messages whose impact is only a speed group get that speed group on every decoded segment.
      if (impact && impact->m_speedGroup != SpeedGroup::Unknown && impact->m_maxspeed == kMaxspeedNone &&
          impact->m_delayMins == 0)
      {
        TEST_EQUAL(groups.size(), 1, (name, message.m_id, groups));
        TEST_EQUAL(groups.begin()->first, impact->m_speedGroup, (name, message.m_id));
      }
    }
  }

  LOG(LINFO, ("TraFF sample decoding:", decoded, "of", total, "messages decoded,", discarded,
              "discarded as implausible (known),", skipped, "skipped for missing maps, decoding time", totalSec, "s"));
  char const * requireMaps = std::getenv("TRAFFXML_TESTS_REQUIRE_MAPS");
  if (requireMaps && std::string(requireMaps) == "1")
    TEST_EQUAL(skipped, 0, ("Maps are missing for some sample messages"));
}
}  // namespace traff_decoder_tests
