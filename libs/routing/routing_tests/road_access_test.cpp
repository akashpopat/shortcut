#include "testing/testing.hpp"

#include "routing/road_access.hpp"
#include "routing/road_access_serialization.hpp"

#include "routing/routing_tests/index_graph_tools.hpp"

#include "platform/platform_tests_support/helpers.hpp"

#include "coding/reader.hpp"
#include "coding/writer.hpp"

#include "std/target_os.hpp"

#include <cstdlib>
#include <ctime>
#include <string>
#include <vector>

namespace road_access_test
{
using namespace routing;
using namespace routing_test;
using namespace platform::tests_support;
using namespace std;

using TestEdge = TestIndexGraphTopology::Edge;

void FillRoadAccessBySample_1(RoadAccess & roadAccess)
{
  RoadAccess::WayToAccess wayToAccess = {
      {1 /* featureId */, RoadAccess::Type::No},
      {2 /* featureId */, RoadAccess::Type::Private},
  };

  RoadAccess::PointToAccess pointToAccess = {
      {RoadPoint(3 /* featureId */, 0 /* pointId */), RoadAccess::Type::No},
      {RoadPoint(4 /* featureId */, 7 /* pointId */), RoadAccess::Type::Private},
  };

  roadAccess.SetAccess(std::move(wayToAccess), std::move(pointToAccess));
}

void FillRoadAccessBySample_2(RoadAccess & roadAccess)
{
  RoadAccess::WayToAccess wayToAccess = {
      {1 /* featureId */, RoadAccess::Type::Private},
      {2 /* featureId */, RoadAccess::Type::Destination},
  };

  RoadAccess::PointToAccess pointToAccess = {
      {RoadPoint(3 /* featureId */, 10 /* pointId */), RoadAccess::Type::Destination},
      {RoadPoint(4 /* featureId */, 0 /* pointId */), RoadAccess::Type::No},
  };

  roadAccess.SetAccess(std::move(wayToAccess), std::move(pointToAccess));
}

osmoh::OpeningHours ToOH(std::string const & s)
{
  osmoh::OpeningHours res(s);
  TEST(res.IsValid(), (s));
  return res;
}

void FillRoadAccessBySampleConditional_1(RoadAccess & roadAccess)
{
  RoadAccess::Conditional conditional_1;
  conditional_1.Insert(RoadAccess::Type::No, ToOH("Mo-Su"));
  conditional_1.Insert(RoadAccess::Type::Private, ToOH("10:00-18:00"));

  RoadAccess::Conditional conditional_2;
  conditional_2.Insert(RoadAccess::Type::Destination, ToOH("Mo-Fr 10:00-14:00"));

  RoadAccess::Conditional conditional_3;
  conditional_3.Insert(RoadAccess::Type::No, ToOH("Apr - May"));
  conditional_3.Insert(RoadAccess::Type::Destination, ToOH("09:00-13:00"));

  RoadAccess::Conditional conditional_4;
  conditional_4.Insert(RoadAccess::Type::Destination, ToOH("2010 - 2100"));

  RoadAccess::WayToAccessConditional wayToAccessConditional = {{1 /* featureId */, conditional_1},
                                                               {2 /* featureId */, conditional_2}};

  RoadAccess::PointToAccessConditional pointToAccessConditional = {
      {RoadPoint(3 /* featureId */, 0 /* pointId */), conditional_3},
      {RoadPoint(4 /* featureId */, 7 /* pointId */), conditional_4}};

  roadAccess.SetAccessConditional(std::move(wayToAccessConditional), std::move(pointToAccessConditional));
}

void FillRoadAccessBySampleConditional_2(RoadAccess & roadAccess)
{
  RoadAccess::Conditional conditional_1;
  conditional_1.Insert(RoadAccess::Type::Private, ToOH("Mo"));

  RoadAccess::Conditional conditional_2;
  conditional_2.Insert(RoadAccess::Type::No, ToOH("Apr-May 03:00-04:25"));
  conditional_2.Insert(RoadAccess::Type::Private, ToOH("Mo-Sa 12:00-13:00"));

  RoadAccess::Conditional conditional_3;
  conditional_3.Insert(RoadAccess::Type::Destination, ToOH("2010-2098"));

  RoadAccess::Conditional conditional_4;
  conditional_4.Insert(RoadAccess::Type::No, ToOH("Nov-Apr"));
  conditional_4.Insert(RoadAccess::Type::No, ToOH("19:00-21:00"));

  RoadAccess::WayToAccessConditional wayToAccessConditional = {{1 /* featureId */, conditional_1},
                                                               {2 /* featureId */, conditional_2}};

  RoadAccess::PointToAccessConditional pointToAccessConditional = {
      {RoadPoint(3 /* featureId */, 10 /* pointId */), conditional_3},
      {RoadPoint(4 /* featureId */, 2 /* pointId */), conditional_4}};

  roadAccess.SetAccessConditional(std::move(wayToAccessConditional), std::move(pointToAccessConditional));
}

class RoadAccessSerDesTest
{
public:
  void Serialize(RoadAccessSerializer::RoadAccessByVehicleType const & roadAccessAllTypes)
  {
    MemWriter writer(m_buffer);
    RoadAccessSerializer::Serialize(writer, roadAccessAllTypes);
  }

  void TestDeserialize(VehicleType vehicleType, RoadAccess const & answer)
  {
    RoadAccess deserializedRoadAccess;

    MemReader memReader(m_buffer.data(), m_buffer.size());
    ReaderSource<MemReader> src(memReader);
    RoadAccessSerializer::Deserialize(src, vehicleType, deserializedRoadAccess);
    TEST_EQUAL(answer, deserializedRoadAccess, ());
  }

  void ClearBuffer() { m_buffer.clear(); }

private:
  vector<uint8_t> m_buffer;
};

UNIT_CLASS_TEST(RoadAccessSerDesTest, RoadAccess_Serdes)
{
  RoadAccess roadAccessCar;
  FillRoadAccessBySample_1(roadAccessCar);

  RoadAccess roadAccessPedestrian;
  FillRoadAccessBySample_2(roadAccessPedestrian);

  RoadAccessSerializer::RoadAccessByVehicleType roadAccessAllTypes;
  roadAccessAllTypes[static_cast<size_t>(VehicleType::Car)] = roadAccessCar;
  roadAccessAllTypes[static_cast<size_t>(VehicleType::Pedestrian)] = roadAccessPedestrian;

  Serialize(roadAccessAllTypes);
  TestDeserialize(VehicleType::Car, roadAccessCar);
  TestDeserialize(VehicleType::Pedestrian, roadAccessPedestrian);
}

UNIT_CLASS_TEST(RoadAccessSerDesTest, RoadAccess_Serdes_Conditional_One_Vehicle)
{
  auto constexpr kVehicleTypeCount = static_cast<size_t>(VehicleType::Count);
  for (size_t vehicleTypeId = 0; vehicleTypeId < kVehicleTypeCount; ++vehicleTypeId)
  {
    RoadAccess roadAccess;
    FillRoadAccessBySampleConditional_1(roadAccess);

    RoadAccessSerializer::RoadAccessByVehicleType roadAccessAllTypes;
    roadAccessAllTypes[vehicleTypeId] = roadAccess;

    Serialize(roadAccessAllTypes);
    TestDeserialize(static_cast<VehicleType>(vehicleTypeId), roadAccess);
    ClearBuffer();
  }
}

UNIT_CLASS_TEST(RoadAccessSerDesTest, RoadAccess_Serdes_Conditional_Several_Vehicles)
{
  RoadAccess roadAccessCar;
  FillRoadAccessBySampleConditional_1(roadAccessCar);

  RoadAccess roadAccessPedestrian;
  FillRoadAccessBySampleConditional_2(roadAccessPedestrian);

  RoadAccessSerializer::RoadAccessByVehicleType roadAccessAllTypes;
  roadAccessAllTypes[static_cast<size_t>(VehicleType::Car)] = roadAccessCar;
  roadAccessAllTypes[static_cast<size_t>(VehicleType::Pedestrian)] = roadAccessPedestrian;

  Serialize(roadAccessAllTypes);
  TestDeserialize(VehicleType::Car, roadAccessCar);
  TestDeserialize(VehicleType::Pedestrian, roadAccessPedestrian);
}

UNIT_CLASS_TEST(RoadAccessSerDesTest, RoadAccess_Serdes_Conditional_Mixed_Several_Vehicles)
{
  RoadAccess roadAccessCar;
  FillRoadAccessBySampleConditional_1(roadAccessCar);
  FillRoadAccessBySample_1(roadAccessCar);

  RoadAccess roadAccessPedestrian;
  FillRoadAccessBySampleConditional_2(roadAccessPedestrian);
  FillRoadAccessBySample_2(roadAccessPedestrian);

  RoadAccessSerializer::RoadAccessByVehicleType roadAccessAllTypes;
  roadAccessAllTypes[static_cast<size_t>(VehicleType::Car)] = roadAccessCar;
  roadAccessAllTypes[static_cast<size_t>(VehicleType::Pedestrian)] = roadAccessPedestrian;

  Serialize(roadAccessAllTypes);
  TestDeserialize(VehicleType::Car, roadAccessCar);
  TestDeserialize(VehicleType::Pedestrian, roadAccessPedestrian);
}

UNIT_TEST(RoadAccess_WayBlocked)
{
  // Add edges to the graph in the following format: (from, to, weight).
  // Block edges in the following format: (from, to).

  uint32_t const numVertices = 4;
  TestIndexGraphTopology graph(numVertices);

  graph.AddDirectedEdge(0, 1, 1.0);
  graph.AddDirectedEdge(1, 2, 1.0);
  graph.AddDirectedEdge(2, 3, 1.0);

  double const expectedWeight = 0.0;
  vector<TestEdge> const expectedEdges = {};

  graph.SetEdgeAccess(1, 2, RoadAccess::Type::No);

  TestTopologyGraph(graph, 0, 3, false /* pathFound */, expectedWeight, expectedEdges);
}

UNIT_TEST(RoadAccess_WayBlocking)
{
  uint32_t const numVertices = 6;
  TestIndexGraphTopology graph(numVertices);

  graph.AddDirectedEdge(0, 1, 1.0);
  graph.AddDirectedEdge(1, 2, 1.0);
  graph.AddDirectedEdge(2, 5, 1.0);
  graph.AddDirectedEdge(0, 3, 1.0);
  graph.AddDirectedEdge(3, 4, 2.0);
  graph.AddDirectedEdge(4, 5, 1.0);

  double expectedWeight;
  vector<TestEdge> expectedEdges;

  expectedWeight = 3.0;
  expectedEdges = {{0, 1}, {1, 2}, {2, 5}};
  TestTopologyGraph(graph, 0, 5, true /* pathFound */, expectedWeight, expectedEdges);

  // Test avoid access=private while we have route with RoadAccess::Type::Yes.
  graph.SetEdgeAccess(1, 2, RoadAccess::Type::Private);
  expectedWeight = 4.0;
  expectedEdges = {{0, 3}, {3, 4}, {4, 5}};
  TestTopologyGraph(graph, 0, 5, true /* pathFound */, expectedWeight, expectedEdges);

  // Test avoid access=destination while we have route with RoadAccess::Type::Yes.
  graph.SetEdgeAccess(1, 2, RoadAccess::Type::Destination);
  TestTopologyGraph(graph, 0, 5, true /* pathFound */, expectedWeight, expectedEdges);

  // Test avoid access=no while we have route with RoadAccess::Type::Yes.
  graph.SetEdgeAccess(1, 2, RoadAccess::Type::No);
  TestTopologyGraph(graph, 0, 5, true /* pathFound */, expectedWeight, expectedEdges);

  // Test it's possible to build the route because private usage restriction is not strict:
  // we use minimal possible number of access=yes/access={private, destination} crossing
  // but allow to use private/destination if there is no other way.
  graph.SetEdgeAccess(3, 4, RoadAccess::Type::Private);
  TestTopologyGraph(graph, 0, 5, true /* pathFound */, expectedWeight, expectedEdges);

  // Test we have the same behaviour for access=destination.
  graph.SetEdgeAccess(3, 4, RoadAccess::Type::Destination);
  TestTopologyGraph(graph, 0, 5, true /* pathFound */, expectedWeight, expectedEdges);

  // Test we have strict restriction for access=no and can not build route.
  graph.SetEdgeAccess(3, 4, RoadAccess::Type::No);
  TestTopologyGraph(graph, 0, 5, false /* pathFound */, expectedWeight, expectedEdges);
}

UNIT_TEST(RoadAccess_BarrierBypassing)
{
  uint32_t const numVertices = 6;
  TestIndexGraphTopology graph(numVertices);

  graph.AddDirectedEdge(0, 1, 1.0);
  graph.AddDirectedEdge(1, 2, 1.0);
  graph.AddDirectedEdge(2, 5, 1.0);
  graph.AddDirectedEdge(0, 3, 1.0);
  graph.AddDirectedEdge(3, 4, 2.0);
  graph.AddDirectedEdge(4, 5, 1.0);

  double expectedWeight;
  vector<TestEdge> expectedEdges;

  expectedWeight = 3.0;
  expectedEdges = {{0, 1}, {1, 2}, {2, 5}};
  TestTopologyGraph(graph, 0, 5, true /* pathFound */, expectedWeight, expectedEdges);

  // Test avoid access=private while we have route with RoadAccess::Type::Yes.
  graph.SetVertexAccess(1, RoadAccess::Type::Private);
  expectedWeight = 4.0;
  expectedEdges = {{0, 3}, {3, 4}, {4, 5}};
  TestTopologyGraph(graph, 0, 5, true /* pathFound */, expectedWeight, expectedEdges);

  // Test avoid access=destination while we have route with RoadAccess::Type::Yes.
  graph.SetVertexAccess(1, RoadAccess::Type::Destination);
  TestTopologyGraph(graph, 0, 5, true /* pathFound */, expectedWeight, expectedEdges);

  // Test avoid access=no while we have route with RoadAccess::Type::Yes.
  graph.SetVertexAccess(1, RoadAccess::Type::No);
  TestTopologyGraph(graph, 0, 5, true /* pathFound */, expectedWeight, expectedEdges);

  // Test it's possible to build the route because private usage restriction is not strict:
  // we use minimal possible number of access=yes/access={private, destination} crossing
  // but allow to use private/destination if there is no other way.
  graph.SetVertexAccess(3, RoadAccess::Type::Private);
  TestTopologyGraph(graph, 0, 5, true /* pathFound */, expectedWeight, expectedEdges);

  // Test we have the same behaviour for access=destination.
  graph.SetVertexAccess(3, RoadAccess::Type::Destination);
  TestTopologyGraph(graph, 0, 5, true /* pathFound */, expectedWeight, expectedEdges);

  // Test we have strict restriction for access=no and can not build route.
  graph.SetVertexAccess(3, RoadAccess::Type::No);
  TestTopologyGraph(graph, 0, 5, false /* pathFound */, expectedWeight, expectedEdges);
}

UNIT_TEST(RoadAccess_WayBlockedConditional)
{
  uint32_t const numVertices = 4;
  TestIndexGraphTopology graph(numVertices);

  graph.AddDirectedEdge(0, 1, 1.0);
  graph.AddDirectedEdge(1, 2, 1.0);
  graph.AddDirectedEdge(2, 3, 1.0);

  double expectedWeight = 3.0;
  vector<TestEdge> expectedEdges = {{0, 1}, {1, 2}, {2, 3}};
  TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight, expectedEdges);

  graph.SetEdgeAccessConditional(1, 2, RoadAccess::Type::No, "Jan - Jul");

  auto const april = []() { return GetUnixtimeByDate(2020, Month::Apr, 1, 12 /* hh */, 00 /* mm */); };

  graph.SetCurrentTimeGetter(april);
  expectedWeight = 0;
  expectedEdges = {};
  TestTopologyGraph(graph, 0 /* from */, 3 /* to */, false /* pathFound */, expectedWeight, expectedEdges);

  auto const november = []() { return GetUnixtimeByDate(2020, Month::Nov, 1, 12 /* hh */, 00 /* mm */); };

  graph.SetCurrentTimeGetter(november);
  expectedWeight = 3.0;
  expectedEdges = {{0, 1}, {1, 2}, {2, 3}};
  TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight, expectedEdges);
}

// UNIT_TEST(RoadAccess_PointBlockedConditional)
//{
//   uint32_t const numVertices = 4;
//   TestIndexGraphTopology graph(numVertices);
//
//   graph.AddDirectedEdge(0, 1, 1.0);
//   graph.AddDirectedEdge(1, 2, 1.0);
//   graph.AddDirectedEdge(2, 3, 1.0);
//
//   double expectedWeight = 3.0;
//   vector<TestEdge> expectedEdges = {{0, 1}, {1, 2}, {2, 3}};
//   TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight,
//                     expectedEdges);
//
//   graph.SetVertexAccessConditional(1, RoadAccess::Type::No, "Jan - Jul");
//
//   auto const april = []() {
//     return GetUnixtimeByDate(2020, Month::Apr, 1, 12 /* hh */, 00 /* mm */);
//   };
//
//   graph.SetCurrentTimeGetter(april);
//   expectedWeight = 0;
//   expectedEdges = {};
//   TestTopologyGraph(graph, 0 /* from */, 3 /* to */, false /* pathFound */, expectedWeight,
//                     expectedEdges);
//
//   auto const november = []() {
//     return GetUnixtimeByDate(2020, Month::Nov, 1, 12 /* hh */, 00 /* mm */);
//   };
//
//   graph.SetCurrentTimeGetter(november);
//   expectedWeight = 3.0;
//   expectedEdges = {{0, 1}, {1, 2}, {2, 3}};
//   TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight,
//                     expectedEdges);
// }

UNIT_TEST(RoadAccess_WayBlockedAvoidConditional)
{
  uint32_t const numVertices = 4;
  TestIndexGraphTopology graph(numVertices);

  graph.AddDirectedEdge(0, 1, 1.0);
  graph.AddDirectedEdge(0, 2, 10.0);
  graph.AddDirectedEdge(1, 3, 1.0);
  graph.AddDirectedEdge(2, 3, 10.0);

  double expectedWeight = 2.0;
  vector<TestEdge> expectedEdges = {{0, 1}, {1, 3}};
  TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight, expectedEdges);

  graph.SetEdgeAccessConditional(0, 1, RoadAccess::Type::No, "Mo-Fr 10:00 - 19:00");

  auto const mondayAlmostTenHours = []()
  { return GetUnixtimeByWeekday(2020, Month::Apr, Weekday::Monday, 9 /* hh */, 50 /* mm */); };

  // In this time we probably will able to pass 0->1 edge, but we are not sure, so we should avoid
  // such edges.
  graph.SetCurrentTimeGetter(mondayAlmostTenHours);
  expectedWeight = 20.0;
  expectedEdges = {{0, 2}, {2, 3}};
  TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight, expectedEdges);

  graph.SetEdgeAccess(0, 2, RoadAccess::Type::No);

  // But if this is the only path (we blocked 0->2 above), we should pass edge 0->1 anyway.
  graph.SetCurrentTimeGetter(mondayAlmostTenHours);
  expectedWeight = 2.0;
  expectedEdges = {{0, 1}, {1, 3}};
  TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight, expectedEdges);

  auto const mondayTwelveHours = []()
  { return GetUnixtimeByWeekday(2020, Month::Apr, Weekday::Monday, 12 /* hh */, 00 /* mm */); };

  // But if we sure that in this time edge: 0->1 will be blocked, we definitely should not pass
  // 0->1. In this case no way will be found.
  graph.SetCurrentTimeGetter(mondayTwelveHours);
  expectedWeight = 0.0;
  expectedEdges = {};
  TestTopologyGraph(graph, 0 /* from */, 3 /* to */, false /* pathFound */, expectedWeight, expectedEdges);
}

// UNIT_TEST(RoadAccess_PointBlockedAvoidConditional)
//{
//   uint32_t const numVertices = 4;
//   TestIndexGraphTopology graph(numVertices);
//
//   graph.AddDirectedEdge(0, 1, 1.0);
//   graph.AddDirectedEdge(0, 2, 10.0);
//   graph.AddDirectedEdge(1, 3, 1.0);
//   graph.AddDirectedEdge(2, 3, 10.0);
//
//   double expectedWeight = 2.0;
//   vector<TestEdge> expectedEdges = {{0, 1}, {1, 3}};
//   TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight,
//                     expectedEdges);
//
//   graph.SetVertexAccessConditional(1, RoadAccess::Type::No, "Mo-Fr 10:00 - 19:00");
//
//   auto const mondayAlmostTenHours = []() {
//     return GetUnixtimeByDate(2020, Month::Apr, Weekday::Monday, 9 /* hh */, 50 /* mm */);
//   };
//
//   // In this time we probably will able to pass vertex: 1, but we are not sure, so we should avoid
//   // such edges.
//   graph.SetCurrentTimeGetter(mondayAlmostTenHours);
//   expectedWeight = 20.0;
//   expectedEdges = {{0, 2}, {2, 3}};
//   TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight,
//                     expectedEdges);
//
//   graph.SetEdgeAccess(0, 2, RoadAccess::Type::No);
//
//   // But if this is the only path (we blocked 0->2 above), we should pass through vertex: 1 anyway.
//   graph.SetCurrentTimeGetter(mondayAlmostTenHours);
//   expectedWeight = 2.0;
//   expectedEdges = {{0, 1}, {1, 3}};
//   TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight,
//                     expectedEdges);
//
//   auto const mondayTwelveHours = []() {
//     return GetUnixtimeByDate(2020, Month::Apr, Weekday::Monday, 12 /* hh */, 00 /* mm */);
//   };
//
//   // But if we sure that in this time vertex: 1 will be blocked, we definitely should not pass
//   // through vertex: 1. In this case no way will be found.
//   graph.SetCurrentTimeGetter(mondayTwelveHours);
//   expectedWeight = 0.0;
//   expectedEdges = {};
//   TestTopologyGraph(graph, 0 /* from */, 3 /* to */, false /* pathFound */, expectedWeight,
//                     expectedEdges);
// }

UNIT_TEST(RoadAccess_WayBlockedConditional_Yes_No)
{
  uint32_t const numVertices = 4;
  TestIndexGraphTopology graph(numVertices);

  graph.AddDirectedEdge(0, 1, 1.0);
  graph.AddDirectedEdge(1, 2, 1.0);
  graph.AddDirectedEdge(2, 3, 1.0);

  double expectedWeight = 3.0;
  vector<TestEdge> expectedEdges = {{0, 1}, {1, 2}, {2, 3}};
  TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight, expectedEdges);

  graph.SetEdgeAccessConditional(1, 2, RoadAccess::Type::No, "Mo-Fr");
  graph.SetEdgeAccessConditional(1, 2, RoadAccess::Type::Yes, "Sa-Su");

  auto const tuesday = []()
  { return GetUnixtimeByWeekday(2020, Month::Apr, Weekday::Tuesday, 10 /* hh */, 00 /* mm */); };

  // Way is blocked from Monday to Friday
  graph.SetCurrentTimeGetter(tuesday);
  expectedWeight = 0;
  expectedEdges = {};
  TestTopologyGraph(graph, 0 /* from */, 3 /* to */, false /* pathFound */, expectedWeight, expectedEdges);

  auto const saturday = []()
  { return GetUnixtimeByWeekday(2020, Month::Nov, Weekday::Saturday, 10 /* hh */, 00 /* mm */); };

  // And open from Saturday to Sunday
  graph.SetCurrentTimeGetter(saturday);
  expectedWeight = 3.0;
  expectedEdges = {{0, 1}, {1, 2}, {2, 3}};
  TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight, expectedEdges);
}

// UNIT_TEST(RoadAccess_PointBlockedConditional_Yes_No)
//{
//   uint32_t const numVertices = 4;
//   TestIndexGraphTopology graph(numVertices);
//
//   graph.AddDirectedEdge(0, 1, 1.0);
//   graph.AddDirectedEdge(1, 2, 1.0);
//   graph.AddDirectedEdge(2, 3, 1.0);
//
//   double expectedWeight = 3.0;
//   vector<TestEdge> expectedEdges = {{0, 1}, {1, 2}, {2, 3}};
//   TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight,
//                     expectedEdges);
//
//   graph.SetVertexAccessConditional(1, RoadAccess::Type::No, "Mo-Fr");
//   graph.SetVertexAccessConditional(1, RoadAccess::Type::Yes, "Sa-Su");
//
//   auto const tuesday = []() {
//     return GetUnixtimeByDate(2020, Month::Apr, Weekday::Tuesday, 10 /* hh */, 00 /* mm */);
//   };
//
//   // Way is blocked from Monday to Friday
//   graph.SetCurrentTimeGetter(tuesday);
//   expectedWeight = 0;
//   expectedEdges = {};
//   TestTopologyGraph(graph, 0 /* from */, 3 /* to */, false /* pathFound */, expectedWeight,
//                     expectedEdges);
//
//   auto const saturday = []() {
//     return GetUnixtimeByDate(2020, Month::Nov, Weekday::Saturday, 10 /* hh */, 00 /* mm */);
//   };
//
//   // And open from Saturday to Sunday
//   graph.SetCurrentTimeGetter(saturday);
//   expectedWeight = 3.0;
//   expectedEdges = {{0, 1}, {1, 2}, {2, 3}};
//   TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight,
//                     expectedEdges);
// }

UNIT_TEST(RoadAccess_WayBlockedAvoidPrivateConditional)
{
  uint32_t const numVertices = 4;
  TestIndexGraphTopology graph(numVertices);

  graph.AddDirectedEdge(0, 1, 1.0);
  graph.AddDirectedEdge(0, 2, 10.0);
  graph.AddDirectedEdge(1, 3, 1.0);
  graph.AddDirectedEdge(2, 3, 10.0);

  double expectedWeight = 2.0;
  vector<TestEdge> expectedEdges = {{0, 1}, {1, 3}};
  TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight, expectedEdges);

  graph.SetEdgeAccessConditional(0, 1, RoadAccess::Type::Private, "Mo-Fr 19:00 - 23:00");

  auto const mondayAlmostTwentyHalfHours = []()
  { return GetUnixtimeByWeekday(2020, Month::Apr, Weekday::Monday, 20 /* hh */, 30 /* mm */); };

  // We should avoid ways with private accesses. At 20:30 edge: 0->1 definitely has private access,
  // thus the answer is: 0->2->3.
  graph.SetCurrentTimeGetter(mondayAlmostTwentyHalfHours);
  expectedWeight = 20.0;
  expectedEdges = {{0, 2}, {2, 3}};
  TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight, expectedEdges);

  graph.SetEdgeAccess(0, 2, RoadAccess::Type::No);

  // But if this is the only path (we blocked 0->2 above), we should pass through edge: 0->1 anyway.
  graph.SetCurrentTimeGetter(mondayAlmostTwentyHalfHours);
  expectedWeight = 2.0;
  expectedEdges = {{0, 1}, {1, 3}};
  TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight, expectedEdges);
}

UNIT_TEST(RoadAccess_WayBlockedAlwaysNoExceptMonday)
{
  uint32_t const numVertices = 4;
  TestIndexGraphTopology graph(numVertices);

  graph.AddDirectedEdge(0, 1, 1.0);
  graph.AddDirectedEdge(1, 2, 1.0);
  graph.AddDirectedEdge(2, 3, 1.0);

  double expectedWeight = 3.0;
  vector<TestEdge> expectedEdges = {{0, 1}, {1, 2}, {2, 3}};
  TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight, expectedEdges);

  // Always access no for edge: 1->2.
  graph.SetEdgeAccess(1, 2, RoadAccess::Type::No);
  expectedWeight = 0;
  expectedEdges = {};
  TestTopologyGraph(graph, 0 /* from */, 3 /* to */, false /* pathFound */, expectedWeight, expectedEdges);

  // Except Monday, access yes in this day.
  graph.SetEdgeAccessConditional(1, 2, RoadAccess::Type::Yes, "Mo");

  auto const monday = []()
  { return GetUnixtimeByWeekday(2020, Month::Apr, Weekday::Monday, 10 /* hh */, 00 /* mm */); };

  graph.SetCurrentTimeGetter(monday);
  expectedWeight = 3.0;
  expectedEdges = {{0, 1}, {1, 2}, {2, 3}};
  TestTopologyGraph(graph, 0 /* from */, 3 /* to */, true /* pathFound */, expectedWeight, expectedEdges);
}

UNIT_TEST(RoadAccess_WayBlockedWhenStartButOpenWhenReach)
{
  uint32_t const numVertices = 7;
  TestIndexGraphTopology graph(numVertices);

  graph.AddDirectedEdge(0, 1, 1.0);
  graph.AddDirectedEdge(1, 2, 1.0);
  graph.AddDirectedEdge(2, 3, 10800.0);
  graph.AddDirectedEdge(3, 4, 1.0);
  graph.AddDirectedEdge(4, 5, 1.0);

  // Alternative way from |3| to |5|.
  graph.AddDirectedEdge(3, 6, 1000.0);
  graph.AddDirectedEdge(6, 5, 1000.0);

  double expectedWeight = 10804.0;
  vector<TestEdge> expectedEdges = {{0, 1}, {1, 2}, {2, 3}, {3, 4}, {4, 5}};
  TestTopologyGraph(graph, 0 /* from */, 5 /* to */, true /* pathFound */, expectedWeight, expectedEdges);

  auto const startAt_11_50 = []()
  { return GetUnixtimeByWeekday(2020, Month::Apr, Weekday::Monday, 11 /* hh */, 50 /* mm */); };

  graph.SetCurrentTimeGetter(startAt_11_50);
  // When we will be at |3|, current time should be:
  // 11:50:00 + (0, 1) weight + (1, 2) weight + (2, 3) weight == 14:50:01, so we should ignore
  // access: (3, 4).
  graph.SetEdgeAccessConditional(3, 4, RoadAccess::Type::No, "10:00 - 13:00");
  expectedWeight = 10804.0;
  expectedEdges = {{0, 1}, {1, 2}, {2, 3}, {3, 4}, {4, 5}};
  TestTopologyGraph(graph, 0 /* from */, 5 /* to */, true /* pathFound */, expectedWeight, expectedEdges);

  auto const startAt_10_50 = []()
  { return GetUnixtimeByWeekday(2020, Month::Apr, Weekday::Monday, 10 /* hh */, 50 /* mm */); };

  graph.SetCurrentTimeGetter(startAt_10_50);
  // When we will be at |3|, current time should be:
  // 11:50:00 + (0, 1) weight + (1, 2) weight + (2, 3) weight == 12:50:01. This time places in
  // dangerous zone, but we are not sure, so we should chose alternative way.
  expectedWeight = 12802.0;
  expectedEdges = {{0, 1}, {1, 2}, {2, 3}, {3, 6}, {6, 5}};
  TestTopologyGraph(graph, 0 /* from */, 5 /* to */, true /* pathFound */, expectedWeight, expectedEdges);

  // Block alternative way.
  graph.SetEdgeAccess(3, 6, RoadAccess::Type::No);
  // We are still in dangerous zone, but alternative way is blocked, so we should chose dangerous
  // way.
  expectedWeight = 10804.0;
  expectedEdges = {{0, 1}, {1, 2}, {2, 3}, {3, 4}, {4, 5}};
  TestTopologyGraph(graph, 0 /* from */, 5 /* to */, true /* pathFound */, expectedWeight, expectedEdges);

  auto const startAt_9_00 = []()
  { return GetUnixtimeByWeekday(2020, Month::Apr, Weekday::Monday, 9 /* hh */, 00 /* mm */); };

  graph.SetCurrentTimeGetter(startAt_9_00);
  // If we start at 9:00:00 we will arrive at |3| at:
  // 9:00:00 + (0, 1) weight + (1, 2) weight + (2, 3) weight == 12:00:02
  // At this time are sure that (3, 4) way is blocked, so (remember that we also blocked alternative
  // way) no way should be found.
  expectedWeight = 0.0;
  expectedEdges = {};
  TestTopologyGraph(graph, 0 /* from */, 5 /* to */, false /* pathFound */, expectedWeight, expectedEdges);
}

#ifndef OMIM_OS_WINDOWS
/// Sets the process time zone for a scope and restores the previous one afterwards.
struct ScopedTimeZone
{
  explicit ScopedTimeZone(char const * tz)
  {
    if (char const * const oldTz = getenv("TZ"))
    {
      m_wasSet = true;
      m_oldTz = oldTz;
    }
    setenv("TZ", tz, 1 /* overwrite */);
    tzset();
  }

  ~ScopedTimeZone()
  {
    if (m_wasSet)
      setenv("TZ", m_oldTz.c_str(), 1 /* overwrite */);
    else
      unsetenv("TZ");
    tzset();
  }

  bool m_wasSet = false;
  string m_oldTz;
};

// Tests above are written in local time. CI runs in UTC, so check here in a time zone with DST that
// test timestamps have the requested local hour both in winter and in summer.
UNIT_TEST(RoadAccess_TestTimestampsRespectDst)
{
  // POSIX rule for Central European Time, does not need tzdata.
  ScopedTimeZone const guard("CET-1CEST,M3.5.0,M10.5.0/3");

  auto const checkLocalTime = [](time_t timestamp, int expectedHour, int expectedMinute)
  {
    tm local{};
    localtime_r(&timestamp, &local);
    TEST_EQUAL(local.tm_hour, expectedHour, (timestamp));
    TEST_EQUAL(local.tm_min, expectedMinute, (timestamp));
  };

  checkLocalTime(GetUnixtimeByDate(2020, Month::Jan, 15, 12 /* hh */, 30 /* mm */), 12, 30);
  checkLocalTime(GetUnixtimeByDate(2020, Month::Jul, 15, 12 /* hh */, 30 /* mm */), 12, 30);
  checkLocalTime(GetUnixtimeByWeekday(2020, Month::Jan, Weekday::Monday, 10 /* hh */, 50 /* mm */), 10, 50);
  checkLocalTime(GetUnixtimeByWeekday(2020, Month::Apr, Weekday::Monday, 10 /* hh */, 50 /* mm */), 10, 50);

  // "10:00 - 13:00" is evaluated in local time: 12:50 is inside and 13:50 is outside in summer too.
  osmoh::OpeningHours const oh("10:00 - 13:00");
  TEST(oh.IsOpen(GetUnixtimeByDate(2020, Month::Jul, 15, 12 /* hh */, 50 /* mm */)), ());
  TEST(oh.IsClosed(GetUnixtimeByDate(2020, Month::Jul, 15, 13 /* hh */, 50 /* mm */)), ());
}

time_t GetUtcTime(int year, int month, int day, int hours, int minutes)
{
  tm utc{};
  utc.tm_year = year - 1900;
  utc.tm_mon = month - 1;
  utc.tm_mday = day;
  utc.tm_hour = hours;
  utc.tm_min = minutes;
  return timegm(&utc);
}

TimeZone ParseTimeZone(char const * posixTz)
{
  auto const zone = TimeZone::Parse(posixTz);
  TEST(zone, (posixTz));
  return *zone;
}

UNIT_TEST(TimeZone_Parse)
{
  for (char const * invalid : {"", "CET", "-1", "CE-1", "CET-1CEST", "CET-1CEST,M3.5.0", "CET-1CEST,M13.5.0,M10.5.0",
                               "CET-1CEST,M3.6.0,M10.5.0", "CET-1CEST,M3.5.7,M10.5.0", "CET-1CEST,M3.5.0,M10.5.0/",
                               "CET-1CEST,M3.5.0,M10.5.0,", "<+03-3", "CET-1 ", "CET-1CEST,J0,J100", "CET-1:60"})
  {
    TEST(!TimeZone::Parse(invalid), (invalid));
  }

  time_t const winter = GetUtcTime(2020, 1, 15, 12, 0);
  time_t const summer = GetUtcTime(2020, 7, 15, 12, 0);

  TEST_EQUAL(ParseTimeZone("UTC0").GetUtcOffset(summer), 0, ());
  TEST_EQUAL(ParseTimeZone("MSK-3").GetUtcOffset(summer), 3 * 3600, ());
  TEST_EQUAL(ParseTimeZone("MST7").GetUtcOffset(summer), -7 * 3600, ());
  TEST_EQUAL(ParseTimeZone("<+0545>-5:45").GetUtcOffset(winter), 5 * 3600 + 45 * 60, ());
  TEST_EQUAL(ParseTimeZone("<-0930>9:30").GetUtcOffset(winter), -(9 * 3600 + 30 * 60), ());

  // Central Europe: the DST is from 01:00 UTC of the last Sunday of March till 01:00 UTC of the last Sunday of October.
  auto const berlin = ParseTimeZone("CET-1CEST,M3.5.0,M10.5.0/3");
  TEST_EQUAL(berlin.GetUtcOffset(winter), 3600, ());
  TEST_EQUAL(berlin.GetUtcOffset(summer), 7200, ());
  TEST_EQUAL(berlin.GetUtcOffset(GetUtcTime(2020, 3, 29, 1, 0) - 1), 3600, ());
  TEST_EQUAL(berlin.GetUtcOffset(GetUtcTime(2020, 3, 29, 1, 0)), 7200, ());
  TEST_EQUAL(berlin.GetUtcOffset(GetUtcTime(2020, 10, 25, 1, 0) - 1), 7200, ());
  TEST_EQUAL(berlin.GetUtcOffset(GetUtcTime(2020, 10, 25, 1, 0)), 3600, ());
  TEST_EQUAL(berlin.GetUtcOffset(GetUtcTime(2020, 12, 31, 23, 30)), 3600, ());

  // The same moments written with a negative time and without a time zone name.
  auto const nuuk = ParseTimeZone("<-02>2<-01>,M3.5.0/-1,M10.5.0/0");
  TEST_EQUAL(nuuk.GetUtcOffset(GetUtcTime(2020, 3, 29, 1, 0) - 1), -7200, ());
  TEST_EQUAL(nuuk.GetUtcOffset(GetUtcTime(2020, 3, 29, 1, 0)), -3600, ());
  TEST_EQUAL(nuuk.GetUtcOffset(GetUtcTime(2020, 10, 25, 1, 0) - 1), -3600, ());
  TEST_EQUAL(nuuk.GetUtcOffset(GetUtcTime(2020, 10, 25, 1, 0)), -7200, ());

  // Southern hemisphere: the DST starts in October and ends in April.
  auto const sydney = ParseTimeZone("AEST-10AEDT,M10.1.0,M4.1.0/3");
  TEST_EQUAL(sydney.GetUtcOffset(winter), 11 * 3600, ());
  TEST_EQUAL(sydney.GetUtcOffset(summer), 10 * 3600, ());
  TEST_EQUAL(sydney.GetUtcOffset(GetUtcTime(2020, 4, 4, 16, 0) - 1), 11 * 3600, ());
  TEST_EQUAL(sydney.GetUtcOffset(GetUtcTime(2020, 4, 4, 16, 0)), 10 * 3600, ());
  TEST_EQUAL(sydney.GetUtcOffset(GetUtcTime(2020, 10, 3, 16, 0) - 1), 10 * 3600, ());
  TEST_EQUAL(sydney.GetUtcOffset(GetUtcTime(2020, 10, 3, 16, 0)), 11 * 3600, ());
  TEST_EQUAL(sydney.GetUtcOffset(GetUtcTime(2020, 12, 31, 12, 59)), 11 * 3600, ());
  TEST_EQUAL(sydney.GetUtcOffset(GetUtcTime(2020, 12, 31, 13, 0)), 11 * 3600, ());

  // A time of a transition can be more than 24 hours: 02:00 of the Friday after the fourth Thursday of March.
  auto const jerusalem = ParseTimeZone("IST-2IDT,M3.4.4/26,M10.5.0");
  TEST_EQUAL(jerusalem.GetUtcOffset(GetUtcTime(2020, 3, 27, 0, 0) - 1), 2 * 3600, ());
  TEST_EQUAL(jerusalem.GetUtcOffset(GetUtcTime(2020, 3, 27, 0, 0)), 3 * 3600, ());
  TEST_EQUAL(jerusalem.GetUtcOffset(GetUtcTime(2020, 10, 24, 23, 0) - 1), 3 * 3600, ());
  TEST_EQUAL(jerusalem.GetUtcOffset(GetUtcTime(2020, 10, 24, 23, 0)), 2 * 3600, ());

  // Days of year: Jn does not count February 29, n does.
  auto const julian = ParseTimeZone("AAA0BBB,J60/0,J300/0");
  TEST_EQUAL(julian.GetUtcOffset(GetUtcTime(2024, 2, 29, 12, 0)), 0, ());
  TEST_EQUAL(julian.GetUtcOffset(GetUtcTime(2024, 3, 1, 0, 0)), 3600, ());
  TEST_EQUAL(julian.GetUtcOffset(GetUtcTime(2023, 3, 1, 0, 0)), 3600, ());
  auto const zeroBased = ParseTimeZone("AAA0BBB,59/0,300/0");
  TEST_EQUAL(zeroBased.GetUtcOffset(GetUtcTime(2024, 2, 29, 12, 0)), 3600, ());
  TEST_EQUAL(zeroBased.GetUtcOffset(GetUtcTime(2023, 2, 28, 12, 0)), 0, ());
  TEST_EQUAL(zeroBased.GetUtcOffset(GetUtcTime(2023, 3, 1, 0, 0)), 3600, ());

  TEST(ParseTimeZone("CET-1CEST,M3.5.0,M10.5.0/3") == ParseTimeZone("AAA-1BBB-2,M3.5.0/2,M10.5.0/3"), ());
  TEST(!(ParseTimeZone("CET-1CEST,M3.5.0,M10.5.0/3") == ParseTimeZone("CET-1")), ());
}

// TimeZone gives the same local time as the C library for the same POSIX TZ string.
UNIT_TEST(TimeZone_ToLocalTimeMatchesLocaltime)
{
  for (char const * posixTz : {"UTC0", "CET-1CEST,M3.5.0,M10.5.0/3", "GMT0BST,M3.5.0/1,M10.5.0",
                               "PST8PDT,M3.2.0,M11.1.0", "NST3:30NDT,M3.2.0,M11.1.0", "NZST-12NZDT,M9.5.0,M4.1.0/3",
                               "<+1030>-10:30<+11>-11,M10.1.0,M4.1.0", "<+0530>-5:30", "<-03>3"})
  {
    ScopedTimeZone const guard(posixTz);
    auto const zone = ParseTimeZone(posixTz);

    // Four years (with a leap one) with a step which gives different minutes and days of week.
    time_t const begin = GetUtcTime(2023, 1, 1, 0, 0);
    time_t const end = GetUtcTime(2027, 1, 1, 0, 0);
    for (time_t t = begin; t < end; t += 47 * 60 + 13)
    {
      tm expected{};
      localtime_r(&t, &expected);
      tm const actual = zone.ToLocalTime(t);

      bool const equal = actual.tm_year == expected.tm_year && actual.tm_mon == expected.tm_mon &&
                         actual.tm_mday == expected.tm_mday && actual.tm_hour == expected.tm_hour &&
                         actual.tm_min == expected.tm_min && actual.tm_sec == expected.tm_sec &&
                         actual.tm_wday == expected.tm_wday && actual.tm_yday == expected.tm_yday &&
                         (actual.tm_isdst > 0) == (expected.tm_isdst > 0);
      TEST(equal, (posixTz, t));
      TEST_EQUAL(GetDeviceUtcOffset(t), zone.GetUtcOffset(t), (posixTz, t));
    }
  }
}

UNIT_TEST(TimeZone_OfMwm)
{
  TEST(!GetMwmTimeZones("World"), ());
  TEST(!GetMwmTimeZones(""), ());
  TEST(!GetMwmTimeZones("No such region"), ());

  time_t const winter = GetUtcTime(2025, 1, 15, 12, 0);
  time_t const summer = GetUtcTime(2025, 7, 15, 12, 0);

  auto const checkMainZone = [&](char const * mwmName, int32_t winterOffset, int32_t summerOffset, bool isSplit)
  {
    auto const * zones = GetMwmTimeZones(mwmName);
    TEST(zones, (mwmName));
    TEST_EQUAL(zones->m_main.GetUtcOffset(winter), winterOffset, (mwmName));
    TEST_EQUAL(zones->m_main.GetUtcOffset(summer), summerOffset, (mwmName));
    TEST_EQUAL(zones->m_other[0].has_value(), isSplit, (mwmName));
  };

  checkMainZone("Germany_Berlin", 3600, 7200, false);
  checkMainZone("UK_England_Greater London", 0, 3600, false);
  checkMainZone("US_New York_New York", -5 * 3600, -4 * 3600, false);
  checkMainZone("US_Arizona_Phoenix", -7 * 3600, -7 * 3600, false);
  checkMainZone("India_Delhi", 5 * 3600 + 1800, 5 * 3600 + 1800, false);
  checkMainZone("Japan_Kanto_Tokyo", 9 * 3600, 9 * 3600, false);
  checkMainZone("Australia_Sydney", 11 * 3600, 10 * 3600, false);
  checkMainZone("Russia_Moscow", 3 * 3600, 3 * 3600, false);
  checkMainZone("Nepal_Kathmandu", 5 * 3600 + 2700, 5 * 3600 + 2700, false);
  // Mountain time in the south, Pacific time in the north.
  checkMainZone("US_Idaho_North", -7 * 3600, -6 * 3600, true);
  TEST_EQUAL(GetMwmTimeZones("US_Idaho_North")->m_other[0]->GetUtcOffset(winter), -8 * 3600, ());

  // The waters of a neighbour across the sea are not a zone of a region (#355): the UK waters of the Strait of
  // Dover, the French waters around the Channel Islands and the waters of the Channel Islands.
  checkMainZone("France_Nord-Pas-de-Calais_Pas-de-Calais", 3600, 7200, false);
  checkMainZone("Belgium_West Flanders", 3600, 7200, false);
  checkMainZone("France_Lower Normandy_Manche", 3600, 7200, false);
  checkMainZone("France_Brittany_Cotes-dArmor", 3600, 7200, false);
  checkMainZone("Jersey", 0, 3600, false);
  checkMainZone("Guernsey", 0, 3600, false);
}

/// @return Access to a road with "access:conditional = no @ (|openingHours|)" in the region |mwmName| at |utc|.
pair<RoadAccess::Type, RoadAccess::Confidence> GetConditionalAccess(char const * mwmName, char const * openingHours,
                                                                    time_t utc)
{
  uint32_t constexpr kFeatureId = 1;

  RoadAccess::Conditional conditional;
  conditional.Insert(RoadAccess::Type::No, osmoh::OpeningHours(openingHours));
  RoadAccess::WayToAccessConditional wayToAccessConditional = {{kFeatureId, conditional}};

  RoadAccess roadAccess;
  roadAccess.SetAccessConditional(std::move(wayToAccessConditional), {});
  roadAccess.SetCurrentTimeGetter([utc] { return utc; });
  roadAccess.SetTimeZones(mwmName ? GetMwmTimeZones(mwmName) : nullptr);
  return roadAccess.GetAccess(kFeatureId, RouteWeight(0.0 /* weight */));
}

// access:conditional is written in the local time of a road. It should be checked in the time zone
// of the mwm region, not in the time zone of the device.
UNIT_TEST(RoadAccess_ConditionalInTimeZoneOfRegion)
{
  using Type = RoadAccess::Type;
  using Confidence = RoadAccess::Confidence;

  pair<Type, Confidence> const closedSure = {Type::No, Confidence::Sure};
  pair<Type, Confidence> const closedMaybe = {Type::No, Confidence::Maybe};
  pair<Type, Confidence> const open = {Type::Yes, Confidence::Sure};

  {
    // The device is in California: UTC-8 in winter, UTC-7 in summer.
    ScopedTimeZone const guard("PST8PDT,M3.2.0,M11.1.0");

    // 12:00 in Berlin in winter (CET, UTC+1) and in summer (CEST, UTC+2), it is night in California.
    TEST_EQUAL(GetConditionalAccess("Germany_Berlin", "10:00-14:00", GetUtcTime(2020, 1, 15, 11, 0)), closedSure, ());
    TEST_EQUAL(GetConditionalAccess("Germany_Berlin", "10:00-14:00", GetUtcTime(2020, 7, 15, 10, 0)), closedSure, ());
    // 12:00 in California is the evening in Berlin.
    TEST_EQUAL(GetConditionalAccess("Germany_Berlin", "10:00-14:00", GetUtcTime(2020, 1, 15, 20, 0)), open, ());
    TEST_EQUAL(GetConditionalAccess("Germany_Berlin", "10:00-14:00", GetUtcTime(2020, 7, 15, 19, 0)), open, ());

    // 07:30 UTC is 08:30 in Berlin in winter and 09:30 in summer. The condition is checked an hour
    // before and an hour after the moment: 07:30 is out of 08:00-11:00 and 08:30 is inside.
    TEST_EQUAL(GetConditionalAccess("Germany_Berlin", "08:00-11:00", GetUtcTime(2020, 1, 15, 7, 30)), closedMaybe, ());
    TEST_EQUAL(GetConditionalAccess("Germany_Berlin", "08:00-11:00", GetUtcTime(2020, 7, 15, 7, 30)), closedSure, ());

    // Days of week are local too: 23:00 UTC of Friday, January 17 is 08:00 of Saturday in Tokyo.
    TEST_EQUAL(GetConditionalAccess("Japan_Kanto_Tokyo", "Sa 06:00-10:00", GetUtcTime(2020, 1, 17, 23, 0)), closedSure,
               ());
    TEST_EQUAL(GetConditionalAccess("Japan_Kanto_Tokyo", "Fr 06:00-10:00", GetUtcTime(2020, 1, 17, 23, 0)), open, ());

    // Time zone of the device is used for an unknown region: 12:00 in California.
    TEST_EQUAL(GetConditionalAccess(nullptr, "10:00-14:00", GetUtcTime(2020, 1, 15, 20, 0)), closedSure, ());
    TEST_EQUAL(GetConditionalAccess("No such region", "10:00-14:00", GetUtcTime(2020, 7, 15, 19, 0)), closedSure, ());
  }

  {
    // The device is in Berlin.
    ScopedTimeZone const guard("CET-1CEST,M3.5.0,M10.5.0/3");

    // 12:00 in New York in winter (EST, UTC-5) and in summer (EDT, UTC-4).
    TEST_EQUAL(GetConditionalAccess("US_New York_New York", "10:00-14:00", GetUtcTime(2020, 1, 15, 17, 0)), closedSure,
               ());
    TEST_EQUAL(GetConditionalAccess("US_New York_New York", "10:00-14:00", GetUtcTime(2020, 7, 15, 16, 0)), closedSure,
               ());
    // 12:00 in Berlin is the morning in New York.
    TEST_EQUAL(GetConditionalAccess("US_New York_New York", "10:00-14:00", GetUtcTime(2020, 1, 15, 11, 0)), open, ());
    TEST_EQUAL(GetConditionalAccess("US_New York_New York", "10:00-14:00", GetUtcTime(2020, 7, 15, 10, 0)), open, ());

    // March 15, 2020: the DST has already started in New York (UTC-4), but not in Berlin yet.
    TEST_EQUAL(GetConditionalAccess("US_New York_New York", "10:00-14:00", GetUtcTime(2020, 3, 15, 16, 0)), closedSure,
               ());

    // No DST in India (UTC+5:30): 12:00 in Delhi.
    TEST_EQUAL(GetConditionalAccess("India_Delhi", "10:00-14:00", GetUtcTime(2020, 1, 15, 6, 30)), closedSure, ());
    TEST_EQUAL(GetConditionalAccess("India_Delhi", "10:00-14:00", GetUtcTime(2020, 7, 15, 6, 30)), closedSure, ());

    // Nothing changes for roads in the time zone of the device.
    TEST_EQUAL(GetConditionalAccess("Germany_Berlin", "10:00-14:00", GetUtcTime(2020, 7, 15, 10, 0)), closedSure, ());
    TEST_EQUAL(GetConditionalAccess("France_Ile-de-France_Paris", "10:00-14:00", GetUtcTime(2020, 1, 15, 11, 0)),
               closedSure, ());
  }
}

// A region can be split between time zones and we don't know the zone of a road. The zone of the
// device is used if it is one of the zones of the region, the zone of the largest part otherwise.
UNIT_TEST(RoadAccess_ConditionalInRegionWithSeveralTimeZones)
{
  using Type = RoadAccess::Type;
  using Confidence = RoadAccess::Confidence;

  pair<Type, Confidence> const closedSure = {Type::No, Confidence::Sure};
  pair<Type, Confidence> const open = {Type::Yes, Confidence::Sure};

  // US_Idaho_North: Mountain time (UTC-7, UTC-6 in summer) in the larger southern part and
  // Pacific time (UTC-8, UTC-7 in summer) in the north.
  time_t const mountainNoonWinter = GetUtcTime(2020, 1, 15, 19, 0);
  time_t const mountainNoonSummer = GetUtcTime(2020, 7, 15, 18, 0);
  time_t const pacificNoonWinter = GetUtcTime(2020, 1, 15, 20, 0);
  time_t const pacificNoonSummer = GetUtcTime(2020, 7, 15, 19, 0);
  char const * const kNoon = "11:00-13:00";

  {
    // The device is far away.
    ScopedTimeZone const guard("CET-1CEST,M3.5.0,M10.5.0/3");
    TEST_EQUAL(GetConditionalAccess("US_Idaho_North", kNoon, mountainNoonWinter), closedSure, ());
    TEST_EQUAL(GetConditionalAccess("US_Idaho_North", kNoon, mountainNoonSummer), closedSure, ());
    TEST_EQUAL(GetConditionalAccess("US_Idaho_North", kNoon, mountainNoonWinter + 3 * 3600), open, ());
  }
  {
    // The device is in the Mountain time.
    ScopedTimeZone const guard("MST7MDT,M3.2.0,M11.1.0");
    TEST_EQUAL(GetConditionalAccess("US_Idaho_North", kNoon, mountainNoonWinter), closedSure, ());
    TEST_EQUAL(GetConditionalAccess("US_Idaho_North", kNoon, mountainNoonSummer), closedSure, ());
  }
  {
    // The device is in the Pacific time.
    ScopedTimeZone const guard("PST8PDT,M3.2.0,M11.1.0");
    TEST_EQUAL(GetConditionalAccess("US_Idaho_North", kNoon, pacificNoonWinter), closedSure, ());
    TEST_EQUAL(GetConditionalAccess("US_Idaho_North", kNoon, pacificNoonSummer), closedSure, ());
    TEST_EQUAL(GetConditionalAccess("US_Idaho_North", kNoon, pacificNoonWinter + 3 * 3600), open, ());
  }
}

// Cuba keeps the summer time (UTC-4) in the winter of 2026/27, a dated change which a POSIX TZ string
// can't express. The region is not in the table, so the time of the device is used.
UNIT_TEST(RoadAccess_CubaResidentNow)
{
  time_t const t = GetUtcTime(2026, 12, 26, 12, 0);
  ScopedTimeZone const guard("America/Havana");
  TEST_EQUAL(GetDeviceUtcOffset(t), -4 * 3600, ());
  // 09:00 in Havana.
  TEST_EQUAL(GetConditionalAccess("Cuba", "08:00-10:00", GetUtcTime(2026, 12, 26, 13, 0)),
             make_pair(RoadAccess::Type::No, RoadAccess::Confidence::Sure), ());
}

// The generator drops a region if the POSIX TZ string of one of its zones disagrees with the time zone
// database in the next years. Then the time zone of the device is used for the region.
UNIT_TEST(RoadAccess_RegionWithDroppedZoneUsesDeviceTimeZone)
{
  TEST(!GetMwmTimeZones("Cuba"), ());

  // The device is in Berlin: 12:00 CET is 06:00 in Havana.
  ScopedTimeZone const guard("CET-1CEST,M3.5.0,M10.5.0/3");
  TEST_EQUAL(GetConditionalAccess("Cuba", "11:00-13:00", GetUtcTime(2026, 12, 26, 11, 0)),
             make_pair(RoadAccess::Type::No, RoadAccess::Confidence::Sure), ());
}

// Broken Hill (UTC+10:30 in summer) is a small part of New South Wales (UTC+11 in summer), but the
// table lists its zone, so people there get their own time.
UNIT_TEST(RoadAccess_BrokenHillResident)
{
  time_t const t = GetUtcTime(2027, 1, 15, 3, 15);
  {
    ScopedTimeZone const guard("Australia/Broken_Hill");
    // 13:45 in Broken Hill: the condition is checked at 12:45 and 14:45.
    TEST_EQUAL(GetConditionalAccess("Australia_New South Wales", "11:00-13:00", t),
               make_pair(RoadAccess::Type::No, RoadAccess::Confidence::Maybe), ());
  }
  {
    // 14:15 in Sydney: the condition is checked at 13:15 and 15:15.
    ScopedTimeZone const guard("Australia/Sydney");
    TEST_EQUAL(GetConditionalAccess("Australia_New South Wales", "11:00-13:00", t),
               make_pair(RoadAccess::Type::Yes, RoadAccess::Confidence::Sure), ());
    // 12:00 in Sydney.
    TEST_EQUAL(GetConditionalAccess("Australia_New South Wales", "11:00-13:00", GetUtcTime(2027, 1, 15, 1, 0)),
               make_pair(RoadAccess::Type::No, RoadAccess::Confidence::Sure), ());
  }
  {
    // A device far away gets the time of the largest part of the region: Sydney.
    ScopedTimeZone const guard("CET-1CEST,M3.5.0,M10.5.0/3");
    TEST_EQUAL(GetConditionalAccess("Australia_New South Wales", "11:00-13:00", t),
               make_pair(RoadAccess::Type::Yes, RoadAccess::Confidence::Sure), ());
  }
}

// Small inhabited zones are in the table whatever their area.
UNIT_TEST(TimeZone_OfMwmSmallZones)
{
  time_t const winter = GetUtcTime(2027, 1, 15, 12, 0);
  auto const hasZone = [winter](char const * mwmName, int32_t offset)
  {
    auto const * zones = GetMwmTimeZones(mwmName);
    TEST(zones, (mwmName));
    for (auto const & zone : zones->m_other)
      if (zone && zone->GetUtcOffset(winter) == offset)
        return true;
    return false;
  };
  TEST(hasZone("Australia_New South Wales", 10 * 3600 + 1800), ());  // Broken Hill, ACDT.
  TEST(hasZone("Australia_New South Wales", 11 * 3600), ());         // Lord Howe Island.
  TEST(hasZone("Australia_New South Wales", 12 * 3600), ());         // Norfolk Island.
  TEST(hasZone("US_Alabama_Montgomery", -5 * 3600), ());             // Phenix City, EST.
  TEST(hasZone("Canada_Nunavut_South", -5 * 3600), ());              // Coral Harbour, EST.
  // Islands: small without their waters.
  TEST(hasZone("US_Alaska", -10 * 3600), ());                           // Adak, HST.
  TEST(hasZone("Chile_North", -5 * 3600), ());                          // Easter Island, summer time.
  TEST(hasZone("New Zealand South_Canterbury", 13 * 3600 + 2700), ());  // Chatham Islands, summer time.
  TEST(hasZone("French Polynesia", -9 * 3600), ());                     // Gambier Islands.
  TEST(hasZone("Canada_Quebek_Southeast_Rimouski", -4 * 3600), ());     // Magdalen Islands, AST.
}

// Planning a trip abroad (#329): the device keeps the time of home, the road is in another region with
// one zone. The time of the region is used even if the route starts there.
UNIT_TEST(RoadAccess_PlanningTripAbroad)
{
  {
    // California device, a road in Berlin: 11:00 UTC is 12:00 in Berlin, 03:00 in California.
    ScopedTimeZone const guard("PST8PDT,M3.2.0,M11.1.0");
    TEST_EQUAL(GetConditionalAccess("Germany_Berlin", "10:00-14:00", GetUtcTime(2027, 1, 15, 11, 0)),
               make_pair(RoadAccess::Type::No, RoadAccess::Confidence::Sure), ());
  }
  {
    // London device, a road in Paris: 12:00 UTC is 13:00 in Paris (checked at 12:00 and 14:00) and
    // 12:00 in London (11:00 and 13:00 would give "maybe").
    ScopedTimeZone const guard("GMT0BST,M3.5.0/1,M10.5.0");
    TEST_EQUAL(GetConditionalAccess("France_Ile-de-France_Paris", "12:00-14:00", GetUtcTime(2027, 1, 15, 12, 0)),
               make_pair(RoadAccess::Type::No, RoadAccess::Confidence::Sure), ());
  }
}
#endif  // OMIM_OS_WINDOWS
}  // namespace road_access_test
