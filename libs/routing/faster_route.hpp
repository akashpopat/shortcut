#pragma once

#include "geometry/point2d.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace routing
{
class IRouter;
class Route;
class RouteBase;

// Shortcut (#362): offering a faster route while following a car route with live traffic.
// The policy is in docs of the traffic design (comaps-triage/designs/live-traffic.md, 4.2).
namespace faster_route
{
/// A search for a faster route starts on a traffic update, at most once in this interval...
inline constexpr std::chrono::minutes kSearchInterval{3};
/// ... or in this one after a search whose route left the current one too close ahead, or at once: the next one,
/// from further on, may find a route which leaves it further ahead.
inline constexpr std::chrono::minutes kSearchRetryInterval{1};
/// A traffic update restarts a search in progress (it copied the traffic when it started) only while it is younger
/// than this, so that a slow search still ends while traffic updates keep coming.
inline constexpr std::chrono::seconds kMaxSearchAgeForRestart{10};
/// A search is cancelled after this long. The router then calls nothing back: a search older than the timeout plus
/// this margin is forgotten, and another one starts.
inline constexpr uint32_t kSearchTimeoutSec = 60;
inline constexpr std::chrono::seconds kSearchTimeoutMargin{5};
/// No search when less than this is left to the finish: there is hardly anything left to save.
inline constexpr double kMinTimeToFinishSec = 10 * 60.0;

/// A faster route is offered only if it saves at least the larger of these: kMinSavingSec, or kMinSavingShare of the
/// time of the part of the current route it replaces (from where it leaves the current route to where it joins it
/// again). Not of the whole remaining time: on a trip with 5 h left, 10 % would be 30 min.
inline constexpr double kMinSavingSec = 5 * 60.0;
inline constexpr double kMinSavingShare = 0.10;
/// Stickiness: the replaced part of the current route counts this much shorter when it is compared, so near-ties
/// stay on the current route.
inline constexpr double kStickinessBias = 0.04;
/// The faster route must leave the current route at least this far ahead of the user, in driving time.
inline constexpr double kMinTimeToDivergenceSec = 30.0;
/// A candidate whose start is this much longer than the part of the current route it replaces before the first shared
/// point (plus 10 %) begins with a detour of its own: it is not compared (see EvaluateFasterRoute()).
inline constexpr double kMaxStartDetourM = 150.0;

/// No offer for this long after any offer...
inline constexpr std::chrono::minutes kOfferCooldown{5};
/// ... no offer of a route which leaves the current one, or joins it again, within kDeclinedDivergenceRadiusM of where
/// a declined offer (or one left unanswered on screen) did, for this long: the same detour from the next exit is the
/// same offer. A new jam elsewhere can still bring an offer ...
inline constexpr std::chrono::minutes kDeclineHold{15};
inline constexpr double kDeclinedDivergenceRadiusM = 200.0;
/// ... and none for this long after a switch to a faster route: a route needs some time to prove itself, and two
/// routes whose jams come and go must not alternate (flapping).
inline constexpr std::chrono::minutes kSwitchHold{10};
/// An offer left unanswered for this long keeps the current route.
inline constexpr std::chrono::seconds kOfferTimeout{15};

// Not done yet (design 4.2): a data-quality gate (offers only on traffic messages younger than ~15 min). The session
// gets colorings without the age of their messages; TraFF messages expire on their own (traff_storage).
// Not done: searching from the point 30 s ahead of the user, so that the faster route leaves the current one ahead by
// construction. The route found would start ahead of the user and would have to be joined to the current one; a
// search which finds a route too close ahead is followed by another one after kSearchRetryInterval instead.
}  // namespace faster_route

/// What happens to a faster route offer. Reported on the GUI thread.
enum class FasterRouteEvent
{
  /// A faster route is offered: show it, and let the driver switch to it or keep the current route.
  Offered,
  /// The driver switched to the faster route (AcceptFasterRoute()).
  Accepted,
  /// The session switched to the faster route without asking (automatic switching is on).
  AutoAccepted,
  /// The driver kept the current route (DeclineFasterRoute()).
  Declined,
  /// The offer was not answered in time: the current route stays.
  TimedOut,
  /// The offer no longer applies: the route changed (rebuild, stop edit, closure), the user left the route or passed
  /// the point where the faster route leaves it, or navigation ended.
  Withdrawn,
};

struct FasterRouteOffer
{
  uint64_t m_id = 0;
  /// Time saved, and the remaining time on the faster route and on the current one, from the user's position.
  double m_savingSec = 0.0;
  double m_timeToEndSec = 0.0;
  double m_currentTimeToEndSec = 0.0;
  /// How far ahead of the user the faster route leaves the current one.
  double m_distanceToDivergenceM = 0.0;
  double m_timeToDivergenceSec = 0.0;
  /// How long the offer waits for an answer (from now, for GetFasterRouteOffer()).
  std::chrono::seconds m_timeout = faster_route::kOfferTimeout;

  /// For a preview: the faster route, from where the search started. It leaves the current route at
  /// |m_divergencePoint|, the start of its segment |m_divergenceSegIdx|, which is |m_divergenceMercFromBegin|
  /// (mercator) from the start of the followed route.
  std::shared_ptr<RouteBase const> m_route;
  size_t m_divergenceSegIdx = 0;
  m2::PointD m_divergencePoint = m2::PointD::Zero();
  double m_divergenceMercFromBegin = 0.0;
};

using FasterRouteCallback = std::function<void(FasterRouteEvent event, FasterRouteOffer const & offer)>;
/// Makes the router which searches for faster routes, next to the router of the followed route. Called on the GUI
/// thread; the router runs on its own thread.
using FasterRouteRouterFactory = std::function<std::unique_ptr<IRouter>()>;

/// The result of comparing a candidate route with the followed one.
struct FasterRouteEvaluation
{
  enum class Verdict
  {
    /// Offer the candidate.
    Faster,
    /// The candidate is the current route.
    SameRoute,
    /// The candidate doesn't start on the current route ahead of the user.
    NoCommonStart,
    /// The candidate leaves the current route too soon (or behind the user).
    DivergenceTooClose,
    /// The candidate goes through a closure.
    Closure,
    /// The candidate doesn't save enough time.
    NotFasterEnough,
  };

  Verdict m_verdict = Verdict::NoCommonStart;
  double m_savingSec = 0.0;
  double m_currentTimeToEndSec = 0.0;
  double m_candidateTimeToEndSec = 0.0;
  double m_timeToDivergenceSec = 0.0;
  double m_distanceToDivergenceM = 0.0;
  /// The time of the part of the current route which the candidate replaces, from the divergence point to where the
  /// candidate joins the current route again (or to the finish).
  double m_replacedTimeSec = 0.0;
  /// Where the candidate joins the current route again: the end of this segment of the current route.
  size_t m_currentRejoinSegIdx = 0;
  /// The first segment which differs, in the current route and in the candidate. The routes leave each other at the
  /// start of these segments.
  size_t m_currentDivergenceSegIdx = 0;
  size_t m_candidateDivergenceSegIdx = 0;
};

/// Where the candidate and the current route part.
struct RouteDivergence
{
  /// The first shared point: the ends of these segments.
  size_t m_currentStartSegIdx = 0;
  size_t m_candidateStartSegIdx = 0;
  /// First differing segments, see FasterRouteEvaluation.
  size_t m_currentSegIdx = 0;
  size_t m_candidateSegIdx = 0;
  /// Where the candidate joins the current route again: the end of this segment of the current route.
  size_t m_currentRejoinSegIdx = 0;
};

/// \brief Finds where |candidate| leaves |current|. The candidate starts near the user, who is on |current| at or after
/// its segment |currentFromSegIdx|. The routes are compared by their points (segment ends), which also works for the
/// fake segments at intermediate stops.
/// \returns FasterRouteEvaluation::Verdict::SameRoute if the candidate follows the current route to its end,
/// NoCommonStart if it doesn't join the current route near its start, or Faster with |divergence| set otherwise.
FasterRouteEvaluation::Verdict FindRouteDivergence(RouteBase const & current, size_t currentFromSegIdx,
                                                   RouteBase const & candidate, RouteDivergence & divergence);

/// \brief Compares |candidate| with the followed route |current| (at the user's position) by the faster route policy:
/// the divergence point at least kMinTimeToDivergenceSec ahead, no closure on the candidate, and a saving of at least
/// max(kMinSavingSec, kMinSavingShare * replaced time) after the stickiness bias. The saving is the difference of the
/// times after the divergence point: before it the routes are the same.
/// |currentFromDistM| is the distance along |current| from which the candidate was searched (where the user was then);
/// without it, the start of segment |currentFromSegIdx|. A candidate which begins with a detour before it joins the
/// current route (see kMaxStartDetourM) gets NoCommonStart: the saving counts only what comes after the first shared
/// point, and the preview shows only what comes after the divergence point.
FasterRouteEvaluation EvaluateFasterRoute(Route const & current, size_t currentFromSegIdx, RouteBase const & candidate,
                                          std::optional<double> currentFromDistM = std::nullopt);

std::string DebugPrint(FasterRouteEvent event);
std::string DebugPrint(FasterRouteEvaluation::Verdict verdict);
}  // namespace routing
