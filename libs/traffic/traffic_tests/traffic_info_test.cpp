#include "testing/testing.hpp"

#include "traffic/iso_time.hpp"
#include "traffic/speed_groups.hpp"
#include "traffic/traffic_info.hpp"

#include "platform/local_country_file.hpp"
#include "platform/platform_tests_support/writable_dir_changer.hpp"

#include "indexer/mwm_set.hpp"

#include <algorithm>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

using namespace std;

namespace traffic
{
namespace
{
string const & kMapTestDir = "traffic-test";

class TestMwmSet : public MwmSet
{
protected:
  // MwmSet overrides:
  unique_ptr<MwmInfo> CreateInfo(platform::LocalCountryFile const &) const override
  {
    unique_ptr<MwmInfo> info(new MwmInfo());
    info->m_version.SetFormat(version::Format::lastFormat);
    return info;
  }

  unique_ptr<MwmValue> CreateValue(MwmInfo & info) const override { return make_unique<MwmValue>(info.GetLocalFile()); }
};
}  // namespace

/*
 * TODO Inherited from MWM/OM, no longer works with TraFF logic (API logic changed).
 * Leaving it here for now, maybe we can derive some TraFF tests from it.
 * This tests retrieval of traffic information from the server.
 */
/*
UNIT_TEST(TrafficInfo_RemoteFile)
{
  WritableDirChanger writableDirChanger(kMapTestDir);
  {
    TestMwmSet mwmSet;
    auto const & r =
        mwmSet.Register(platform::LocalCountryFile::MakeForTesting("traffic_data_test"));
    TrafficInfo trafficInfo(r.first, r.first.GetInfo()->GetVersion());
    string etag;
    TEST(trafficInfo.ReceiveTrafficData(etag), ());
  }
  {
    TestMwmSet mwmSet;
    auto const & r =
        mwmSet.Register(platform::LocalCountryFile::MakeForTesting("traffic_data_test2"));
    TrafficInfo trafficInfo(r.first, r.first.GetInfo()->GetVersion());
    string etag;
    TEST(!trafficInfo.ReceiveTrafficData(etag), ());
  }
  {
    TestMwmSet mwmSet;
    auto const & r =
        mwmSet.Register(platform::LocalCountryFile::MakeForTesting("traffic_data_test", 101010));
    TrafficInfo trafficInfo(r.first, r.first.GetInfo()->GetVersion());
    string etag;
    TEST(trafficInfo.ReceiveTrafficData(etag), ());
  }
}
*/

/*
 * TODO Inherited from MWM/OM, no longer works with TraFF logic (API logic changed).
 * Leaving it here for now, maybe we can derive some TraFF tests from it.
 * This tests serialization of traffic data to files and reading it back, results should be
 * identical and satisfy whatever constraints there are in the app.
 */
/*
UNIT_TEST(TrafficInfo_Serialization)
{
  TrafficInfo::Coloring coloring = {
      {TrafficInfo::RoadSegmentId(0, 0, 0), SpeedGroup::G0},

      {TrafficInfo::RoadSegmentId(1, 0, 0), SpeedGroup::G1},
      {TrafficInfo::RoadSegmentId(1, 0, 1), SpeedGroup::G3},

      {TrafficInfo::RoadSegmentId(5, 0, 0), SpeedGroup::G2},
      {TrafficInfo::RoadSegmentId(5, 0, 1), SpeedGroup::G2},
      {TrafficInfo::RoadSegmentId(5, 1, 0), SpeedGroup::G2},
      {TrafficInfo::RoadSegmentId(5, 1, 1), SpeedGroup::G5},

      {TrafficInfo::RoadSegmentId(4294967295, 0, 0), SpeedGroup::TempBlock},
  };

  vector<TrafficInfo::RoadSegmentId> keys;
  vector<SpeedGroup> values;
  for (auto const & kv : coloring)
  {
    keys.push_back(kv.first);
    values.push_back(kv.second);
  }

  {
    vector<uint8_t> buf;
    TrafficInfo::SerializeTrafficKeys(keys, buf);

    vector<TrafficInfo::RoadSegmentId> deserializedKeys;
    TrafficInfo::DeserializeTrafficKeys(buf, deserializedKeys);

    TEST(is_sorted(keys.begin(), keys.end()), ());
    TEST(is_sorted(deserializedKeys.begin(), deserializedKeys.end()), ());
    TEST_EQUAL(keys, deserializedKeys, ());
  }

  {
    vector<uint8_t> buf;
    TrafficInfo::SerializeTrafficValues(values, buf);

    vector<SpeedGroup> deserializedValues;
    TrafficInfo::DeserializeTrafficValues(buf, deserializedValues);
    TEST_EQUAL(values, deserializedValues, ());
  }
}
*/

/*
 * TODO Inherited from MWM/OM, no longer works with TraFF logic (API logic changed).
 * Leaving it here for now, maybe we can derive some TraFF tests from it.
 * This tests processing of updated traffic data.
 */
/*
UNIT_TEST(TrafficInfo_UpdateTrafficData)
{
  vector<TrafficInfo::RoadSegmentId> const keys = {
      TrafficInfo::RoadSegmentId(0, 0, 0),

      TrafficInfo::RoadSegmentId(1, 0, 0),
      TrafficInfo::RoadSegmentId(1, 0, 1),
  };

  vector<SpeedGroup> const values1 = {
      SpeedGroup::G1,
      SpeedGroup::G2,
      SpeedGroup::G3,
  };

  vector<SpeedGroup> const values2 = {
      SpeedGroup::G4,
      SpeedGroup::G5,
      SpeedGroup::Unknown,
  };

  TrafficInfo info;
  info.SetTrafficKeysForTesting(keys);

  TEST(info.UpdateTrafficData(values1), ());
  for (size_t i = 0; i < keys.size(); ++i)
    TEST_EQUAL(info.GetSpeedGroup(keys[i]), values1[i], ());

  TEST(info.UpdateTrafficData(values2), ());
  for (size_t i = 0; i < keys.size(); ++i)
    TEST_EQUAL(info.GetSpeedGroup(keys[i]), values2[i], ());
}
*/
// Tests of the TraFF-era API (conditional colouring), added by Shortcut.

UNIT_TEST(TrafficInfo_ConditionIsTrueAt)
{
  IsoTime const now = IsoTime::Now();
  IsoTime const inOneHour = IsoTime::SecondsFromNow(3600);
  IsoTime const inTwoHours = IsoTime::SecondsFromNow(2 * 3600);
  IsoTime const inThreeHours = IsoTime::SecondsFromNow(3 * 3600);

  Condition const bounded(inOneHour, inTwoHours);
  TEST(!bounded.IsTrueAt(now), ());
  TEST(bounded.IsTrueAt(inOneHour), ());
  TEST(bounded.IsTrueAt(inTwoHours), ());
  TEST(!bounded.IsTrueAt(inThreeHours), ());

  // An empty start or end time leaves the condition open on that side.
  Condition const fromOneHour(inOneHour, std::nullopt);
  TEST(!fromOneHour.IsTrueAt(now), ());
  TEST(fromOneHour.IsTrueAt(inOneHour), ());
  TEST(fromOneHour.IsTrueAt(inThreeHours), ());

  Condition const untilTwoHours(std::nullopt, inTwoHours);
  TEST(untilTwoHours.IsTrueAt(now), ());
  TEST(untilTwoHours.IsTrueAt(inTwoHours), ());
  TEST(!untilTwoHours.IsTrueAt(inThreeHours), ());
}

UNIT_TEST(TrafficInfo_ConditionIsTrueDuring)
{
  IsoTime const now = IsoTime::Now();
  IsoTime const in1h = IsoTime::SecondsFromNow(3600);
  IsoTime const in2h = IsoTime::SecondsFromNow(2 * 3600);
  IsoTime const in3h = IsoTime::SecondsFromNow(3 * 3600);
  IsoTime const in4h = IsoTime::SecondsFromNow(4 * 3600);

  Condition const bounded(in1h, in2h);
  TEST(!bounded.IsTrueDuring(now, now), ());
  TEST(bounded.IsTrueDuring(now, in1h), ());
  TEST(bounded.IsTrueDuring(now, in4h), ());
  TEST(bounded.IsTrueDuring(in2h, in3h), ());
  TEST(!bounded.IsTrueDuring(in3h, in4h), ());

  Condition const fromTwoHours(in2h, std::nullopt);
  TEST(!fromTwoHours.IsTrueDuring(now, in1h), ());
  TEST(fromTwoHours.IsTrueDuring(in1h, in3h), ());
  TEST(fromTwoHours.IsTrueDuring(in3h, in4h), ());

  Condition const untilTwoHours(std::nullopt, in2h);
  TEST(untilTwoHours.IsTrueDuring(now, in1h), ());
  TEST(!untilTwoHours.IsTrueDuring(in3h, in4h), ());
}

UNIT_TEST(TrafficInfo_ConditionOrder)
{
  IsoTime const in1h = IsoTime::SecondsFromNow(3600);
  IsoTime const in2h = IsoTime::SecondsFromNow(2 * 3600);

  // An empty start time sorts first, an empty end time last.
  TEST(Condition(std::nullopt, in2h) < Condition(in1h, in2h), ());
  TEST(!(Condition(in1h, in2h) < Condition(std::nullopt, in2h)), ());
  TEST(Condition(in1h, in2h) < Condition(in1h, std::nullopt), ());
  TEST(!(Condition(in1h, in2h) < Condition(in1h, in2h)), ());

  std::map<Condition, int> conditions;
  conditions[Condition(in1h, in2h)] = 1;
  conditions[Condition(in1h, in2h)] = 2;
  conditions[Condition(in1h, std::nullopt)] = 3;
  TEST_EQUAL(conditions.size(), 2, ());
  TEST_EQUAL(conditions[Condition(in1h, in2h)], 2, ());
}

UNIT_TEST(TrafficInfo_Coloring)
{
  TrafficInfo::RoadSegmentId const jam(1, 0, TrafficInfo::RoadSegmentId::kForwardDirection);
  TrafficInfo::RoadSegmentId const closure(2, 3, TrafficInfo::RoadSegmentId::kReverseDirection);
  TrafficInfo::RoadSegmentId const tonight(4, 0, TrafficInfo::RoadSegmentId::kForwardDirection);

  IsoTime const in1h = IsoTime::SecondsFromNow(3600);
  IsoTime const in2h = IsoTime::SecondsFromNow(2 * 3600);

  TrafficInfo::Coloring coloring;
  coloring.m_unconditional[jam] = SpeedGroup::G2;
  coloring.m_unconditional[closure] = SpeedGroup::TempBlock;
  coloring.m_conditional[Condition(in1h, in2h)][tonight] = SpeedGroup::TempBlock;
  TEST(coloring.GetNextConditionChange() == in1h, ());

  TrafficInfo const info = TrafficInfo::BuildForTesting(std::move(coloring));
  TEST_EQUAL(info.GetSpeedGroup(jam), SpeedGroup::G2, ());
  TEST_EQUAL(info.GetSpeedGroup(closure), SpeedGroup::TempBlock, ());
  // The other direction of the segment and conditional entries are not unconditional traffic.
  TEST_EQUAL(info.GetSpeedGroup(TrafficInfo::RoadSegmentId(2, 3, TrafficInfo::RoadSegmentId::kForwardDirection)),
             SpeedGroup::Unknown, ());
  TEST_EQUAL(info.GetSpeedGroup(tonight), SpeedGroup::Unknown, ());
}

UNIT_TEST(TrafficInfo_MergeSpeedGroups)
{
  TEST_EQUAL(MergeSpeedGroups(SpeedGroup::G4, SpeedGroup::G1), SpeedGroup::G1, ());
  TEST_EQUAL(MergeSpeedGroups(SpeedGroup::G1, SpeedGroup::G4), SpeedGroup::G1, ());
  TEST_EQUAL(MergeSpeedGroups(SpeedGroup::Unknown, SpeedGroup::G3), SpeedGroup::G3, ());
  TEST_EQUAL(MergeSpeedGroups(SpeedGroup::G5, SpeedGroup::Unknown), SpeedGroup::G5, ());
  TEST_EQUAL(MergeSpeedGroups(SpeedGroup::G0, SpeedGroup::TempBlock), SpeedGroup::TempBlock, ());
  TEST_EQUAL(MergeSpeedGroups(SpeedGroup::TempBlock, SpeedGroup::Unknown), SpeedGroup::TempBlock, ());
}
}  // namespace traffic
