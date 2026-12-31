#include "testing/testing.hpp"

#include "map/bookmark_manager.hpp"
#include "map/framework.hpp"
#include "map/routing_mark.hpp"

#include "drape_frontend/visual_params.hpp"

#include "platform/platform.hpp"

#include <string>
#include <vector>

namespace route_points_layout_tests
{
using Runner = Platform::ThreadRunner;

BookmarkManager::Callbacks MakeCallbacks()
{
  return BookmarkManager::Callbacks(
      []() -> StringsBundle const &
  {
    static StringsBundle const dummyBundle;
    return dummyBundle;
  }, static_cast<BookmarkManager::Callbacks::GetSeacrhAPIFn>(nullptr),
      static_cast<BookmarkManager::Callbacks::CreatedBookmarksCallback>(nullptr),
      static_cast<BookmarkManager::Callbacks::UpdatedBookmarksCallback>(nullptr),
      static_cast<BookmarkManager::Callbacks::DeletedBookmarksCallback>(nullptr),
      static_cast<BookmarkManager::Callbacks::AttachedBookmarksCallback>(nullptr),
      static_cast<BookmarkManager::Callbacks::DetachedBookmarksCallback>(nullptr));
}

RouteMarkData MakePoint(std::string const & title, RouteMarkType type, size_t intermediateIndex, double x)
{
  RouteMarkData data;
  data.m_title = title;
  data.m_pointType = type;
  data.m_intermediateIndex = intermediateIndex;
  data.m_position = {x, 0.0};
  return data;
}

std::vector<std::string> GetTitles(RoutePointsLayout & layout)
{
  std::vector<std::string> titles;
  for (auto const * p : layout.GetRoutePoints())
    titles.push_back(p->GetMarkData().m_title);
  return titles;
}

// Start, A, B, C, Finish.
void AddRoute(RoutePointsLayout & layout)
{
  layout.AddRoutePoint(MakePoint("S", RouteMarkType::Start, 0, 0.0));
  layout.AddRoutePoint(MakePoint("F", RouteMarkType::Finish, 0, 10.0));
  layout.AddRoutePoint(MakePoint("A", RouteMarkType::Intermediate, 0, 1.0));
  layout.AddRoutePoint(MakePoint("B", RouteMarkType::Intermediate, 1, 2.0));
  layout.AddRoutePoint(MakePoint("C", RouteMarkType::Intermediate, 2, 3.0));
}

UNIT_CLASS_TEST(Runner, RoutePointsLayout_InsertIntermediatePointKeepsOrder)
{
  BookmarkManager bmManager(MakeCallbacks());
  bmManager.EnableTestMode(true);
  RoutePointsLayout layout(bmManager);
  AddRoute(layout);
  TEST_EQUAL(GetTitles(layout), (std::vector<std::string>{"S", "A", "B", "C", "F"}), ());

  // Before B: three points after the new one.
  TEST(layout.InsertIntermediatePoint(MakePoint("X", RouteMarkType::Start, 0, 1.5), 3), ());
  TEST_EQUAL(GetTitles(layout), (std::vector<std::string>{"S", "A", "X", "B", "C", "F"}), ());
  // Before the finish.
  TEST(layout.InsertIntermediatePoint(MakePoint("Y", RouteMarkType::Finish, 0, 9.0), 1), ());
  TEST_EQUAL(GetTitles(layout), (std::vector<std::string>{"S", "A", "X", "B", "C", "Y", "F"}), ());
  // Not before the start, not after the finish.
  TEST(!layout.InsertIntermediatePoint(MakePoint("Z", RouteMarkType::Intermediate, 0, 0.5), 7), ());
  TEST(!layout.InsertIntermediatePoint(MakePoint("Z", RouteMarkType::Intermediate, 0, 0.5), 0), ());
  TEST_EQUAL(layout.GetRoutePointsCount(), 7, ());

  auto const * x = layout.GetRoutePointFromEnd(4);
  TEST(x, ());
  TEST(x->GetRoutePointType() == RouteMarkType::Intermediate, ());
  TEST_EQUAL(x->GetMarkData().m_title, "X", ());
  TEST_EQUAL(layout.GetPointsAfter(RouteMarkType::Intermediate, x->GetIntermediateIndex()), 4, ());
  TEST_EQUAL(layout.GetPointsAfter(RouteMarkType::Finish, 0), 0, ());
  TEST_EQUAL(layout.GetPointsAfter(RouteMarkType::Start, 0), 6, ());
  TEST(!layout.GetPointsAfter(RouteMarkType::Intermediate, 42), ());
}

// Passed intermediate points are removed when a route is rebuilt while navigating, and the indexes of
// the others keep a gap. Points counted from the end still match the checkpoints ahead.
UNIT_CLASS_TEST(Runner, RoutePointsLayout_InsertAfterPassedPointsWereRemoved)
{
  BookmarkManager bmManager(MakeCallbacks());
  bmManager.EnableTestMode(true);
  RoutePointsLayout layout(bmManager);
  AddRoute(layout);

  layout.PassRoutePoint(RouteMarkType::Intermediate, 0);
  layout.PassRoutePoint(RouteMarkType::Intermediate, 1);
  layout.RemovePassedPoints();
  TEST_EQUAL(GetTitles(layout), (std::vector<std::string>{"S", "C", "F"}), ());
  TEST_EQUAL(layout.GetRoutePointFromEnd(1)->GetIntermediateIndex(), 2, ());

  // Before the finish, after C with its index 2.
  TEST(layout.InsertIntermediatePoint(MakePoint("Y", RouteMarkType::Intermediate, 0, 9.0), 1), ());
  TEST_EQUAL(GetTitles(layout), (std::vector<std::string>{"S", "C", "Y", "F"}), ());
  // Before C.
  TEST(layout.InsertIntermediatePoint(MakePoint("X", RouteMarkType::Intermediate, 0, 2.5), 3), ());
  TEST_EQUAL(GetTitles(layout), (std::vector<std::string>{"S", "X", "C", "Y", "F"}), ());
  // The new points are not passed and are visible.
  for (auto const * p : layout.GetRoutePoints())
  {
    TEST(!p->IsPassed(), ());
    TEST(p->IsVisible(), ());
  }
}

// The route marks to pass when the checkpoints ahead are known: every point before them except the start,
// whatever passed points were removed.
UNIT_CLASS_TEST(Runner, RoutePointsLayout_GetPointsToPass)
{
  BookmarkManager bmManager(MakeCallbacks());
  bmManager.EnableTestMode(true);
  RoutePointsLayout layout(bmManager);
  AddRoute(layout);

  using Points = std::vector<std::pair<RouteMarkType, size_t>>;
  // S, A, B, C, F with 4 points ahead: nothing to pass.
  TEST(layout.GetPointsToPass(4).empty(), ());
  // A is passed.
  TEST(layout.GetPointsToPass(3) == (Points{{RouteMarkType::Intermediate, 0}}), ());
  layout.PassRoutePoint(RouteMarkType::Intermediate, 0);
  TEST(layout.GetPointsToPass(3).empty(), ());

  // After a reroute A is removed. B was passed since: the old checkpoint index of B (2) is the index of C
  // among the marks now, but B is found from the end.
  layout.RemovePassedPoints();
  TEST(layout.GetPointsToPass(2) == (Points{{RouteMarkType::Intermediate, 1}}), ());
  // The finish is reached.
  TEST(layout.GetPointsToPass(0) ==
           (Points{{RouteMarkType::Intermediate, 1}, {RouteMarkType::Intermediate, 2}, {RouteMarkType::Finish, 0}}),
       ());
}

// Without a followed route the stops can't be changed while navigating: the apps use the planning flow.
UNIT_TEST(RoutingManager_StopEditsNeedNavigation)
{
  Framework framework(FrameworkParams(false /* m_enableDiffs */));
  auto & routingManager = framework.GetRoutingManager();
  bool failed = false;
  routingManager.SetStopEditFailedCallback([&failed](bool, routing::RouterResultCode) { failed = true; });

  TEST(!routingManager.AddStopWhileNavigating(MakePoint("X", RouteMarkType::Intermediate, 0, 1.0)), ());
  TEST(!routingManager.RemoveStopWhileNavigating(RouteMarkType::Intermediate, 0), ());

  // Planning, not following.
  routingManager.AddRoutePoint(MakePoint("S", RouteMarkType::Start, 0, 0.0));
  routingManager.AddRoutePoint(MakePoint("F", RouteMarkType::Finish, 0, 10.0));
  routingManager.AddRoutePoint(MakePoint("A", RouteMarkType::Intermediate, 0, 5.0), false);
  TEST(!routingManager.AddStopWhileNavigating(MakePoint("X", RouteMarkType::Intermediate, 0, 1.0)), ());
  TEST(!routingManager.RemoveStopWhileNavigating(RouteMarkType::Intermediate, 0), ());
  TEST_EQUAL(routingManager.GetRoutePointsCount(), 3, ());
  TEST(!failed, ());
  routingManager.RemoveRoutePoints();
}

// TrafficManager listens to the routing session too: that must not replace the callback of RoutingManager, which
// clears the alternative routes and their ETA balloons when a route is built (also with traffic off).
UNIT_TEST(RoutingManager_BuildingClearsAlternativesWithTrafficManager)
{
  df::VisualParams::Init(1.0, 1024);  // For the ETA balloon.
  Framework framework(FrameworkParams(false /* m_enableDiffs */));
  auto & bmManager = framework.GetBookmarkManager();
  bmManager.GetEditSession().CreateUserMark<RouteAltMark>(m2::PointD(1.0, 1.0));
  TEST_EQUAL(bmManager.GetUserMarkIds(UserMark::Type::ROUTE_ALT).size(), 1, ());

  auto & session = framework.GetRoutingManager().RoutingSession();
  session.SetState(routing::SessionState::RouteBuilding);
  TEST(bmManager.GetUserMarkIds(UserMark::Type::ROUTE_ALT).empty(), ());
  session.SetState(routing::SessionState::NoValidRoute);
}
}  // namespace route_points_layout_tests
