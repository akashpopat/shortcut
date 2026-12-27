#include "routing/checkpoint_predictor.hpp"

#include "routing/checkpoints.hpp"
#include "routing/route.hpp"

#include "geometry/mercator.hpp"
#include "geometry/parametrized_segment.hpp"

#include "base/assert.hpp"

#include <algorithm>
#include <limits>

namespace routing
{
using namespace std;

// static
double CheckpointPredictor::CalculateDeltaMeters(m2::PointD const & from, m2::PointD const & to,
                                                 m2::PointD const & between)
{
  double const directDist = mercator::DistanceOnEarth(from, to);
  double const distThroughPoint = mercator::DistanceOnEarth(from, between) + mercator::DistanceOnEarth(between, to);
  return distThroughPoint - directDist;
}

size_t CheckpointPredictor::PredictPosition(vector<m2::PointD> const & points, m2::PointD const & point) const
{
  double constexpr kInvalidDistance = numeric_limits<double>::max();
  double minDeltaMeters = kInvalidDistance;
  size_t minDeltaIdx = 0;
  // Checkpoints include start, all the intermediate points and finish.
  size_t const checkpointNum = points.size() + 2 /* for start and finish points */;
  for (size_t i = 0; i + 1 != checkpointNum; ++i)
  {
    double const delta = CalculateDeltaMeters(GetCheckpoint(points, i), GetCheckpoint(points, i + 1), point);
    if (minDeltaMeters > delta)
    {
      minDeltaMeters = delta;
      minDeltaIdx = i;
    }
  }

  CHECK_NOT_EQUAL(minDeltaMeters, kInvalidDistance, ());
  return minDeltaIdx;
}

size_t PredictPositionAlongRoute(Route const & route, Checkpoints const & checkpoints, m2::PointD const & point)
{
  auto const & points = checkpoints.GetPoints();
  size_t const finishIdx = points.size() - 1;
  size_t const firstAheadIdx = checkpoints.GetPassedIdx() + 1;
  if (firstAheadIdx >= finishIdx)
    return finishIdx;

  auto const & poly = route.GetFollowedPolyline();
  auto const & subroutes = route.GetSubroutes();
  if (!poly.IsValid() || subroutes.size() != checkpoints.GetNumSubroutes())
  {
    // The route doesn't match the checkpoints. Order the stops ahead by straight-line distance.
    vector<m2::PointD> const ahead(points.begin() + firstAheadIdx, points.end() - 1);
    CheckpointPredictor const predictor(points[firstAheadIdx - 1], points.back());
    return firstAheadIdx + predictor.PredictPosition(ahead, point);
  }

  auto const & segDistM = poly.GetSegDistanceMeters();
  auto const & polyline = poly.GetPolyline();
  auto const distFromStartToPointM = [&](size_t pointIdx) { return pointIdx == 0 ? 0.0 : segDistM[pointIdx - 1]; };

  // Project |point| to the route ahead of the current position.
  size_t const currentIdx = poly.GetCurrentIter().m_ind;
  double minDistM = numeric_limits<double>::max();
  double pointDistAlongM = poly.GetDistanceFromStartMeters();
  for (size_t i = currentIdx; i + 1 < polyline.GetSize(); ++i)
  {
    m2::ParametrizedSegment<m2::PointD> const segment(polyline.GetPoint(i), polyline.GetPoint(i + 1));
    m2::PointD const proj = segment.ClosestPointTo(point);
    double const distM = mercator::DistanceOnEarth(proj, point);
    if (distM < minDistM)
    {
      minDistM = distM;
      pointDistAlongM = distFromStartToPointM(i) + mercator::DistanceOnEarth(polyline.GetPoint(i), proj);
    }
  }

  // Checkpoint |idx| ends subroute |idx - 1|. Skip the stops not farther along the route than |point|.
  size_t idx = firstAheadIdx;
  for (; idx < finishIdx; ++idx)
  {
    size_t const endSegmentIdx = subroutes[idx - 1].GetEndSegmentIdx();
    double const stopDistAlongM = endSegmentIdx == 0 ? 0.0 : segDistM[min(endSegmentIdx, segDistM.size()) - 1];
    if (stopDistAlongM > pointDistAlongM)
      break;
  }
  return idx;
}

m2::PointD const & CheckpointPredictor::GetCheckpoint(vector<m2::PointD> const & points, size_t index) const
{
  if (index == 0)
    return m_start;
  if (index <= points.size())
    return points[index - 1];
  CHECK_EQUAL(index, points.size() + 1, ());
  return m_finish;
}
}  // namespace routing
