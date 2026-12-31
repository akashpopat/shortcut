#pragma once

#include "search/along_route.hpp"

#include "routing/router.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <vector>

class RoutingManager;
class SearchAPI;

namespace base
{
class Cancellable;
class DelayedThreadPool;
}  // namespace base

namespace routing
{
class RouteBase;
}  // namespace routing

// Shortcut: search along the route, the parts that need routing (GitHub issue #359).

// Copies |route| into a snapshot for the search thread. |fromDistM| is the user's distance along
// the route.
std::shared_ptr<search::along_route::RouteSnapshot> MakeAlongRouteSnapshot(routing::RouteBase const & route,
                                                                           double fromDistM);

struct AlongRouteRefineParams
{
  // How many results to refine, best scores first.
  size_t m_topN = 6;
  // Timeout of each routing call.
  uint32_t m_routeTimeoutS = 3;
  // The detour is routed from the route point this far before the POI to the one this far after it.
  double m_beforeM = 3000.0;
  double m_afterM = 5000.0;
  // Far-carriageway results whose routed detour is below this are reachable after all.
  double m_farCarriagewayMinDetourS = 240.0;
};

// Replaces the estimated detours of the best |refineParams.m_topN| results by routed ones:
// time(A -> POI -> B) - time(A -> B), A and B on the route around the POI. Results whose routing
// fails keep the estimate. Then reorders the results with OrderResults(). Runs on any thread that
// owns |router|. Returns the number of refined results.
size_t RefineAlongRouteDetours(routing::IRouter & router, search::along_route::RouteCorridor const & corridor,
                               double fromDistM, std::vector<search::along_route::Result> & results,
                               search::along_route::Params const & params, AlongRouteRefineParams const & refineParams,
                               base::Cancellable const & cancellable);

// Refines detours on its own thread with its own router, so the router of the navigation is never
// blocked. The router is created on the first request and dropped when idle.
class AlongRouteDetourRefiner
{
public:
  using RouterFactory = std::function<std::unique_ptr<routing::IRouter>()>;
  // Called on the refiner thread, unless the request was cancelled.
  using OnDone = std::function<void(std::vector<search::along_route::Result> && results, size_t refinedCount)>;

  explicit AlongRouteDetourRefiner(std::chrono::seconds idleTimeout = std::chrono::minutes(2));
  ~AlongRouteDetourRefiner();

  // Cancels the previous request. |routerKey| identifies the kind of router |factory| makes: the
  // router is made again when it changes.
  void Refine(RouterFactory factory, int routerKey, std::shared_ptr<search::along_route::RouteCorridor const> corridor,
              double fromDistM, std::vector<search::along_route::Result> results, search::along_route::Params params,
              AlongRouteRefineParams refineParams, OnDone onDone);
  void Cancel();
  // Drops the router (and its graph caches) when it is not in use.
  void DropRouter();

private:
  struct Job;
  void DropIfIdle(uint64_t generation);

  std::chrono::seconds const m_idleTimeout;

  // Owned by the refiner thread.
  std::unique_ptr<routing::IRouter> m_router;
  int m_routerKey = -1;

  std::mutex m_mutex;
  std::shared_ptr<Job> m_currentJob;  // Guarded by m_mutex.
  uint64_t m_generation = 0;          // Guarded by m_mutex.

  // Last, so that it is destroyed (and joined) first.
  std::unique_ptr<base::DelayedThreadPool> m_thread;
};

// The API for the UI: search along the followed route and add a result as a stop. GUI thread.
class AlongRouteSearch
{
public:
  using RunOnGuiFn = std::function<void(std::function<void()>)>;

  struct Update
  {
    uint64_t m_requestId = 0;
    uint64_t m_routeId = 0;
    // Ordered by distance ahead, far-carriageway results last; one has m_best.
    std::vector<search::along_route::Result> m_results;
    search::along_route::Results::Status m_status = search::along_route::Results::Status::Ok;
    // True for the first update when the routed detours are still to come in a second one.
    bool m_refining = false;
  };
  using OnUpdate = std::function<void(Update const &)>;

  struct Request
  {
    search::along_route::Category m_category = search::along_route::Category::Fuel;
    // The horizon: how far ahead, in metres and (if positive) in seconds.
    double m_aheadM = 150000.0;
    double m_aheadS = 0.0;
    double m_maxDetourS = 15 * 60;
    size_t m_maxResults = 20;
    bool m_refineDetours = true;
    // Called on the GUI thread once with estimated detours, then, if m_refining was set, once more
    // with routed detours for the best results.
    OnUpdate m_onUpdate;
  };

  AlongRouteSearch(SearchAPI & searchAPI, RoutingManager & routingManager, RunOnGuiFn runOnGui);
  ~AlongRouteSearch();

  // Starts a search along the followed (or planned) route and cancels the previous one.
  // Returns the request id, or 0 if there is no route to search along.
  uint64_t Search(Request request);
  void Cancel();

  // Adds |result| as a stop, without leaving navigation (RoutingManager::AddStopWhileNavigating()).
  // Returns false if the route can't be changed while following; then the caller adds the point
  // as in route planning.
  bool AddStop(search::along_route::Result const & result);

  void OnMemoryWarning();

private:
  void OnSearchResults(uint64_t requestId, uint64_t routeId, search::along_route::Results const & results,
                       std::shared_ptr<search::along_route::Params const> const & params, Request const & request);

  SearchAPI & m_searchAPI;
  RoutingManager & m_routingManager;
  RunOnGuiFn m_runOnGui;
  // Tasks posted to the GUI thread check that the object still exists.
  std::shared_ptr<int> m_lifetime;
  uint64_t m_lastRequestId = 0;
  AlongRouteDetourRefiner m_refiner;
};
