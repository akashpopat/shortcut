#include "routing/faster_route.hpp"

#include "routing/route.hpp"

#include "traffic/speed_groups.hpp"

#include "base/assert.hpp"
#include "base/math.hpp"

#include <algorithm>

namespace routing
{
namespace
{
// Route points closer than this (mercator, about 1 cm) are the same point.
double constexpr kSamePointEps = 1e-7;
// The candidate starts where the user was when the search started. Its first points are looked for this far along
// both routes: the start of the candidate is the projection of the user's position, which is not a point of the
// current route, and the user may have moved on.
double constexpr kMaxStartSearchM = 3000.0;

bool IsSamePoint(RouteSegment const & lhs, RouteSegment const & rhs)
{
  return AlmostEqualAbs(lhs.GetJunction().GetPoint(), rhs.GetJunction().GetPoint(), kSamePointEps);
}
}  // namespace

FasterRouteEvaluation::Verdict FindRouteDivergence(RouteBase const & current, size_t currentFromSegIdx,
                                                   RouteBase const & candidate, RouteDivergence & divergence)
{
  using Verdict = FasterRouteEvaluation::Verdict;
  auto const & cur = current.GetRouteSegments();
  auto const & cand = candidate.GetRouteSegments();
  if (cur.empty() || cand.empty() || currentFromSegIdx >= cur.size())
    return Verdict::NoCommonStart;

  double const curFromM = currentFromSegIdx == 0 ? 0.0 : cur[currentFromSegIdx - 1].GetDistFromBeginningMeters();

  // The first point of the candidate which is a point of the current route ahead of the user.
  bool found = false;
  size_t curIdx = 0;
  size_t candIdx = 0;
  for (size_t c = 0; c < cand.size() && !found; ++c)
  {
    if (c > 0 && cand[c - 1].GetDistFromBeginningMeters() > kMaxStartSearchM)
      break;
    for (size_t i = currentFromSegIdx; i < cur.size(); ++i)
    {
      if (i > currentFromSegIdx && cur[i - 1].GetDistFromBeginningMeters() - curFromM > kMaxStartSearchM)
        break;
      if (IsSamePoint(cur[i], cand[c]))
      {
        found = true;
        curIdx = i;
        candIdx = c;
        break;
      }
    }
  }
  if (!found)
    return Verdict::NoCommonStart;

  // Follow both routes while their points are the same.
  ++curIdx;
  ++candIdx;
  while (curIdx < cur.size() && candIdx < cand.size() && IsSamePoint(cur[curIdx], cand[candIdx]))
  {
    ++curIdx;
    ++candIdx;
  }
  // One route ends where the other goes on: both lead to the same finish, a difference at its very end is not a route.
  if (curIdx == cur.size() || candIdx == cand.size())
    return Verdict::SameRoute;

  divergence.m_currentSegIdx = curIdx;
  divergence.m_candidateSegIdx = candIdx;
  return Verdict::Faster;
}

FasterRouteEvaluation EvaluateFasterRoute(Route const & current, size_t currentFromSegIdx, RouteBase const & candidate)
{
  using Verdict = FasterRouteEvaluation::Verdict;
  FasterRouteEvaluation evaluation;
  if (!current.IsValid() || !candidate.IsValid())
    return evaluation;

  evaluation.m_currentTimeToEndSec = current.GetCurrentTimeToEndSec();
  evaluation.m_candidateTimeToEndSec = evaluation.m_currentTimeToEndSec;

  RouteDivergence divergence;
  evaluation.m_verdict = FindRouteDivergence(current, currentFromSegIdx, candidate, divergence);
  if (evaluation.m_verdict != Verdict::Faster)
    return evaluation;

  auto const & cur = current.GetRouteSegments();
  auto const & cand = candidate.GetRouteSegments();
  CHECK_GREATER(divergence.m_currentSegIdx, 0, ());
  CHECK_GREATER(divergence.m_candidateSegIdx, 0, ());
  evaluation.m_currentDivergenceSegIdx = divergence.m_currentSegIdx;
  evaluation.m_candidateDivergenceSegIdx = divergence.m_candidateSegIdx;

  // The routes part at the end of these segments.
  size_t const curBefore = divergence.m_currentSegIdx - 1;
  size_t const candBefore = divergence.m_candidateSegIdx - 1;
  evaluation.m_timeToDivergenceSec = current.GetCurrentTimeToSegmentSec(curBefore);
  evaluation.m_distanceToDivergenceM = current.GetCurrentDistanceToSegmentMeters(curBefore);

  // Up to the divergence point both routes are the same roads: compare what comes after it.
  double const currentTailSec = cur.back().GetTimeFromBeginningSec() - cur[curBefore].GetTimeFromBeginningSec();
  double const candidateTailSec = cand.back().GetTimeFromBeginningSec() - cand[candBefore].GetTimeFromBeginningSec();
  evaluation.m_savingSec = currentTailSec - candidateTailSec;
  evaluation.m_candidateTimeToEndSec = evaluation.m_currentTimeToEndSec - evaluation.m_savingSec;

  if (evaluation.m_timeToDivergenceSec < faster_route::kMinTimeToDivergenceSec)
  {
    evaluation.m_verdict = Verdict::DivergenceTooClose;
    return evaluation;
  }

  // The router doesn't route through closures, but a closure may come into force on the way (conditional traffic).
  if (std::any_of(cand.begin(), cand.end(),
                  [](RouteSegment const & s) { return s.GetTraffic() == traffic::SpeedGroup::TempBlock; }))
  {
    evaluation.m_verdict = Verdict::Closure;
    return evaluation;
  }

  double const remainingSec = evaluation.m_currentTimeToEndSec;
  double const requiredSec = std::max(faster_route::kMinSavingSec, faster_route::kMinSavingShare * remainingSec);
  double const biasedSavingSec = evaluation.m_savingSec - faster_route::kStickinessBias * remainingSec;
  evaluation.m_verdict = biasedSavingSec >= requiredSec ? Verdict::Faster : Verdict::NotFasterEnough;
  return evaluation;
}

std::string DebugPrint(FasterRouteEvent event)
{
  switch (event)
  {
  case FasterRouteEvent::Offered: return "Offered";
  case FasterRouteEvent::Accepted: return "Accepted";
  case FasterRouteEvent::AutoAccepted: return "AutoAccepted";
  case FasterRouteEvent::Declined: return "Declined";
  case FasterRouteEvent::TimedOut: return "TimedOut";
  case FasterRouteEvent::Withdrawn: return "Withdrawn";
  }
  UNREACHABLE();
}

std::string DebugPrint(FasterRouteEvaluation::Verdict verdict)
{
  using Verdict = FasterRouteEvaluation::Verdict;
  switch (verdict)
  {
  case Verdict::Faster: return "Faster";
  case Verdict::SameRoute: return "SameRoute";
  case Verdict::NoCommonStart: return "NoCommonStart";
  case Verdict::DivergenceTooClose: return "DivergenceTooClose";
  case Verdict::Closure: return "Closure";
  case Verdict::NotFasterEnough: return "NotFasterEnough";
  }
  UNREACHABLE();
}
}  // namespace routing
