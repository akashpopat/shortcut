#include "testing/testing.hpp"

#include "routing/checkpoint_predictor.hpp"
#include "routing/checkpoints.hpp"
#include "routing/route.hpp"

#include "platform/location.hpp"

#include "geometry/mercator.hpp"
#include "geometry/point2d.hpp"
#include "geometry/point_with_altitude.hpp"

#include <cstdint>
#include <utility>
#include <vector>

namespace checkpoint_predictor_test
{
void TestAlmostEqual(double v1, double v2)
{
  double constexpr kEpsMeters = 1.0;
  TEST(AlmostEqualAbs(v1, v2, kEpsMeters), (v1, v2));
}

using routing::CheckpointPredictor;

class CheckpointPredictorTest
{
public:
  CheckpointPredictorTest() : m_predictor({0.0, 0.0} /* start */, {4.0, 0.0} /* finish */) {}

  size_t PredictPosition(std::vector<m2::PointD> const & intermediatePoints, m2::PointD const & point) const
  {
    return m_predictor.PredictPosition(intermediatePoints, point);
  }

  CheckpointPredictor m_predictor;
};

UNIT_CLASS_TEST(CheckpointPredictorTest, CalculateDeltaMetersTest)
{
  TestAlmostEqual(
      CheckpointPredictor::CalculateDeltaMeters({0.0, 0.0} /* from */, {2.0, 0.0} /* to */, {1.0, 0.0} /* between */),
      0.0);
  TestAlmostEqual(
      CheckpointPredictor::CalculateDeltaMeters({0.0, 0.0} /* from */, {2.0, 0.0} /* to */, {3.0, 0.0} /* between */),
      222634.0);
  TestAlmostEqual(
      CheckpointPredictor::CalculateDeltaMeters({0.0, 0.0} /* from */, {2.0, 0.0} /* to */, {-1.0, 0.0} /* between */),
      222634.0);
}

// Zero intermediate point test.
UNIT_CLASS_TEST(CheckpointPredictorTest, PredictPositionTest1)
{
  std::vector<m2::PointD> const intermediatePoints = {};

  TEST_EQUAL(PredictPosition(intermediatePoints, m2::PointD(-0.5, 0.5)), 0, ());
  TEST_EQUAL(PredictPosition(intermediatePoints, m2::PointD(1.5, -0.5)), 0, ());
  TEST_EQUAL(PredictPosition(intermediatePoints, m2::PointD(3.5, 0.7)), 0, ());
  TEST_EQUAL(PredictPosition(intermediatePoints, m2::PointD(5.0, 0.0)), 0, ());
}

// One intermediate point test.
UNIT_CLASS_TEST(CheckpointPredictorTest, PredictPositionTest2)
{
  std::vector<m2::PointD> const intermediatePoints = {{2.0, 0.0}};

  TEST_EQUAL(PredictPosition(intermediatePoints, m2::PointD(-0.5, 0.5)), 0, ());
  TEST_EQUAL(PredictPosition(intermediatePoints, m2::PointD(1.5, -0.5)), 0, ());
  TEST_EQUAL(PredictPosition(intermediatePoints, m2::PointD(3.5, 0.7)), 1, ());
  TEST_EQUAL(PredictPosition(intermediatePoints, m2::PointD(5.0, 0.0)), 1, ());
}

// Three intermediate points test.
UNIT_CLASS_TEST(CheckpointPredictorTest, PredictPositionTest3)
{
  std::vector<m2::PointD> const intermediatePoints = {{1.0, 0.0}, {2.0, 0.0}, {3.0, 0.0}};

  TEST_EQUAL(PredictPosition(intermediatePoints, m2::PointD(-0.5, 0.5)), 0, ());
  TEST_EQUAL(PredictPosition(intermediatePoints, m2::PointD(0.5, 0.5)), 0, ());
  TEST_EQUAL(PredictPosition(intermediatePoints, m2::PointD(1.5, -0.5)), 1, ());
  TEST_EQUAL(PredictPosition(intermediatePoints, m2::PointD(2.5, -0.5)), 2, ());
  TEST_EQUAL(PredictPosition(intermediatePoints, m2::PointD(3.5, 0.7)), 3, ());
  TEST_EQUAL(PredictPosition(intermediatePoints, m2::PointD(5.0, 0.0)), 3, ());
}

// A hairpin: east along y = 0 to the stop A, back west along y = 0.001, then north to the finish.
//   F
//   |
//   +-------------------+
//   S===================A
std::vector<m2::PointD> const kHairpin = {{0.0, 0.0}, {0.01, 0.0}, {0.01, 0.001}, {0.0, 0.001}, {0.0, 0.01}};
m2::PointD const kHairpinStop = kHairpin[1];

routing::Route MakeHairpinRoute()
{
  using routing::Route;
  auto const junction = [](m2::PointD const & p) { return geometry::PointWithAltitude(p, 0 /* altitude */); };
  Route route;
  route.SetGeometry(kHairpin.begin(), kHairpin.end());
  // Subroute S -> A is segment 0, A -> F are segments 1..3.
  route.SetSubroutes(
      std::vector<Route::SubrouteAttrs>{Route::SubrouteAttrs(junction(kHairpin[0]), junction(kHairpinStop), 0, 1),
                                        Route::SubrouteAttrs(junction(kHairpinStop), junction(kHairpin.back()), 1, 4)});
  return route;
}

UNIT_TEST(PredictPositionAlongRoute_OrdersByDistanceAlongRoute)
{
  using routing::Checkpoints;
  using routing::PredictPositionAlongRoute;

  auto const route = MakeHairpinRoute();
  Checkpoints const checkpoints({kHairpin.front(), kHairpinStop, kHairpin.back()});

  // Next to the way out: before A.
  TEST_EQUAL(PredictPositionAlongRoute(route, checkpoints, {0.002, -0.0002}), 1, ());
  // Near the start in a straight line, but next to the way back: after A, though straight-line
  // ordering puts it before A.
  m2::PointD const nearWayBack = {0.002, 0.0012};
  TEST_EQUAL(PredictPositionAlongRoute(route, checkpoints, nearWayBack), 2, ());
  TEST_EQUAL(CheckpointPredictor(kHairpin.front(), kHairpin.back()).PredictPosition({kHairpinStop}, nearWayBack), 0,
             ());
  // Past the finish: still before the finish.
  TEST_EQUAL(PredictPositionAlongRoute(route, checkpoints, {0.0, 0.02}), 2, ());
}

UNIT_TEST(PredictPositionAlongRoute_PassedPointsAndPositionBehind)
{
  using routing::Checkpoints;
  using routing::PredictPositionAlongRoute;

  auto route = MakeHairpinRoute();
  Checkpoints checkpoints({kHairpin.front(), kHairpinStop, kHairpin.back()});

  // The user passed A and drives back west along y = 0.001.
  route.PassNextSubroute();
  checkpoints.PassNextPoint();
  location::GpsInfo info;
  info.m_longitude = mercator::XToLon(0.005);
  info.m_latitude = mercator::YToLat(0.001);
  info.m_horizontalAccuracy = 2.0;
  TEST(route.MoveIterator(info), ());
  TEST_EQUAL(route.GetFollowedPolyline().GetCurrentIter().m_ind, 2, ());

  // A is passed: the stop goes before the finish whatever its place.
  TEST_EQUAL(PredictPositionAlongRoute(route, checkpoints, {0.002, -0.0002}), 2, ());
  TEST_EQUAL(PredictPositionAlongRoute(route, checkpoints, {0.002, 0.0012}), 2, ());

  // With a second stop B on the way back, a point behind the user becomes the next stop.
  Checkpoints withB({kHairpin.front(), kHairpinStop, {0.0, 0.001}, kHairpin.back()});
  withB.PassNextPoint();
  auto const junction = [](m2::PointD const & p) { return geometry::PointWithAltitude(p, 0 /* altitude */); };
  using routing::Route;
  route.SetSubroutes(
      std::vector<Route::SubrouteAttrs>{Route::SubrouteAttrs(junction(kHairpin[0]), junction(kHairpinStop), 0, 1),
                                        Route::SubrouteAttrs(junction(kHairpinStop), junction(kHairpin[3]), 1, 3),
                                        Route::SubrouteAttrs(junction(kHairpin[3]), junction(kHairpin.back()), 3, 4)},
      1 /* currentIdx */);
  // Behind the user on the way back, and on the way out: next.
  TEST_EQUAL(PredictPositionAlongRoute(route, withB, {0.008, 0.0012}), 2, ());
  TEST_EQUAL(PredictPositionAlongRoute(route, withB, {0.007, -0.0002}), 2, ());
  // Ahead of the user, before B.
  TEST_EQUAL(PredictPositionAlongRoute(route, withB, {0.002, 0.0012}), 2, ());
  // After B.
  TEST_EQUAL(PredictPositionAlongRoute(route, withB, {-0.0002, 0.005}), 3, ());
}

UNIT_TEST(Checkpoints_InsertAndRemovePoint)
{
  routing::Checkpoints checkpoints({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}});
  checkpoints.PassNextPoint();
  checkpoints.InsertPoint(2, {1.5, 0.0});
  TEST_EQUAL(checkpoints.GetPoints(), (std::vector<m2::PointD>{{0.0, 0.0}, {1.0, 0.0}, {1.5, 0.0}, {2.0, 0.0}}), ());
  TEST_EQUAL(checkpoints.GetPassedIdx(), 1, ());
  checkpoints.RemovePoint(2);
  TEST_EQUAL(checkpoints.GetPoints(), (std::vector<m2::PointD>{{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}}), ());
}
}  // namespace checkpoint_predictor_test
