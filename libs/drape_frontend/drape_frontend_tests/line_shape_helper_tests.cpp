#include "testing/testing.hpp"

#include "drape_frontend/line_shape_helper.hpp"

#include "geometry/point2d.hpp"

#include <vector>

namespace line_shape_helper_tests
{
using namespace df;

std::vector<LineSegment> MakeSegments(std::vector<m2::PointD> const & path)
{
  std::vector<LineSegment> segments;
  ConstructLineSegments(path, {}, segments);
  for (size_t i = 0; i < segments.size(); ++i)
  {
    UpdateNormals(&segments[i], i > 0 ? &segments[i - 1] : nullptr,
                  i + 1 < segments.size() ? &segments[i + 1] : nullptr);
  }
  return segments;
}

// A route that reaches a stop and comes back the same way has two exactly reversed segments.
// Generating a round join between them used to hit an ASSERT in GenerateJoinNormals (debug builds abort).
UNIT_TEST(LineShapeHelper_ReversedSegmentsGetNoJoin)
{
  auto const segments = MakeSegments({{0.0, 0.0}, {10.0, 0.0}, {0.0, 0.0}});
  TEST_EQUAL(segments.size(), 2, ());
  TEST(!segments[0].m_generateJoin, ());
}

UNIT_TEST(LineShapeHelper_ReversedSegmentsGetNoJoin_Diagonal)
{
  auto const segments = MakeSegments({{1.0, 1.0}, {4.0, 5.0}, {1.0, 1.0}, {1.0, 9.0}});
  TEST_EQUAL(segments.size(), 3, ());
  TEST(!segments[0].m_generateJoin, ());
  TEST(segments[1].m_generateJoin, ());
}

UNIT_TEST(LineShapeHelper_OrdinaryTurnsKeepJoin)
{
  // Straight on, then a right angle: both keep their joins.
  auto const segments = MakeSegments({{0.0, 0.0}, {5.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}});
  TEST_EQUAL(segments.size(), 3, ());
  TEST(segments[0].m_generateJoin, ());
  TEST(segments[1].m_generateJoin, ());

  // Same side selection as RouteShape: the join goes on the outer (non-averaged) side.
  bool const isLeft = segments[1].m_hasLeftJoin[EndPoint];
  auto const normals = GenerateJoinNormals(
      dp::RoundJoin, isLeft ? segments[1].m_leftNormals[EndPoint] : segments[1].m_rightNormals[EndPoint],
      isLeft ? segments[2].m_leftNormals[StartPoint] : segments[2].m_rightNormals[StartPoint], 1.0f, isLeft, 1.0f);
  TEST(!normals.empty(), ());
}
}  // namespace line_shape_helper_tests
