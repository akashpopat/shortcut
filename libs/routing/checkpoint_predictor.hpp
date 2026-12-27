#pragma once

#include "geometry/point2d.hpp"

#include <cstdint>
#include <iterator>
#include <vector>

namespace routing
{
class Checkpoints;
class Route;

/// \brief Finds the place of a new stop at |point| among the checkpoints ahead of the user, ordered by
/// distance along |route| (not by straight-line distance like CheckpointPredictor).
/// |point| is projected to the part of |route| ahead of its current position. A point behind the user
/// projects to the current position, so it becomes the next stop.
/// \returns the index in |checkpoints| before which the new stop goes. It is in
/// [checkpoints.GetPassedIdx() + 1, last index]: passed checkpoints stay before the new stop and the
/// finish stays last.
size_t PredictPositionAlongRoute(Route const & route, Checkpoints const & checkpoints, m2::PointD const & point);

/// \brief This class is responsable for prediction of the order of intermediate route points.
/// According to current implementation to find the best place for an adding intermediate points
/// this class inserts an added intermediate point between points at vector
/// {<route start>, <former intermediate points>, <route finish>}, calculates the length
/// of the broken line in meters, and finds the sequence of points which gets the shortest length.
class CheckpointPredictor final
{
  friend class CheckpointPredictorTest;

public:
  CheckpointPredictor(m2::PointD const & start, m2::PointD const & finish) : m_start(start), m_finish(finish) {}

  /// \returns difference between distance |from|->|between| + |between|->|to| and distance |from|->|to|.
  static double CalculateDeltaMeters(m2::PointD const & from, m2::PointD const & to, m2::PointD const & between);

  /// \brief finds the best position for |point| between |points| to minimize the length
  /// of broken line of |m_start|, |points| and |m_finish| with inserted |point| between them.
  /// \param points is a sequence of points on the map.
  /// \param point is a point to be inserted between |points|.
  /// \returns zero based index of a line segment between two points at |points|.
  size_t PredictPosition(std::vector<m2::PointD> const & points, m2::PointD const & point) const;

private:
  /// \returns checkpoint by its |index|.
  /// \note checkpoints is a sequence of points: |m_start|, |points|, |m_finish|.
  m2::PointD const & GetCheckpoint(std::vector<m2::PointD> const & points, size_t index) const;

  m2::PointD const m_start;
  m2::PointD const m_finish;
};
}  // namespace routing
