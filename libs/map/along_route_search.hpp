#pragma once

#include "search/along_route.hpp"

#include "routing/router.hpp"

#include "base/cancellable.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

class RoutingManager;
class SearchAPI;
struct RouteMarkData;

namespace base
{
class DelayedThreadPool;
}  // namespace base

namespace routing
{
class RouteBase;
class RouterDelegate;
}  // namespace routing

// Shortcut: search along the route, the parts that need routing (GitHub issue #359).

// Copies |route| into a snapshot for the search thread. |fromDistM| is the user's distance along
// the route.
std::shared_ptr<search::along_route::RouteSnapshot> MakeAlongRouteSnapshot(routing::RouteBase const & route,
                                                                           double fromDistM);

struct AlongRouteRefineParams
{
  // How many results to refine, best scores first.
  size_t m_topN = 8;
  // Timeout of each routing call.
  uint32_t m_routeTimeoutS = 3;
  // The detour is routed from the route point this far before the POI to the one this far after it.
  double m_beforeM = 3000.0;
  double m_afterM = 5000.0;
  // Far-carriageway results whose routed detour is below this are shown as reachable, with their
  // routed detour. On the A9, services on the far carriageway routed at 280-360 s next to a
  // junction and at 950-1320 s elsewhere.
  double m_farCarriagewayMinDetourS = 480.0;
};

// A cancellable that also cancels the routing call in progress.
class AlongRouteCancellable : public base::Cancellable
{
public:
  void Cancel() override;
  // Sets the routing call in progress, or nullptr when it's done.
  void SetRouterDelegate(routing::RouterDelegate * delegate);

private:
  std::mutex m_delegateMutex;
  routing::RouterDelegate * m_delegate = nullptr;  // Guarded by m_delegateMutex.
};

// Replaces the estimated detours of the best |refineParams.m_topN| results by routed ones:
// time(A -> POI -> B) - time(A -> B), A and B on the route around the POI. Results whose routing
// fails keep the estimate. Results not on the far carriageway whose routed detour is over
// params.m_maxDetourS are dropped. Then reorders the results with OrderResults(). Runs on any
// thread that owns |router|. Returns the number of refined results.
size_t RefineAlongRouteDetours(routing::IRouter & router, search::along_route::RouteCorridor const & corridor,
                               double fromDistM, std::vector<search::along_route::Result> & results,
                               search::along_route::Params const & params, AlongRouteRefineParams const & refineParams,
                               AlongRouteCancellable & cancellable);

// Refines detours on its own thread with its own router, so the router of the navigation is never
// blocked. The router is created on the first request and dropped when idle.
class AlongRouteDetourRefiner
{
public:
  using RouterFactory = std::function<std::unique_ptr<routing::IRouter>()>;
  // Called on the refiner thread for every request. |cancelled| is true if the request was
  // cancelled (by Cancel(), a newer request or the destructor); then |results| may be refined in
  // part, or not at all.
  using OnDone =
      std::function<void(std::vector<search::along_route::Result> && results, size_t refinedCount, bool cancelled)>;

  explicit AlongRouteDetourRefiner(std::chrono::seconds idleTimeout = std::chrono::minutes(2));
  ~AlongRouteDetourRefiner();

  // Cancels the previous request. |routerKey| identifies the kind of router |factory| makes: the
  // router is made again when it changes.
  void Refine(RouterFactory factory, int routerKey, std::shared_ptr<search::along_route::RouteCorridor const> corridor,
              double fromDistM, std::vector<search::along_route::Result> results, search::along_route::Params params,
              AlongRouteRefineParams refineParams, OnDone onDone);
  // Cancels the request in progress, including its routing call.
  void Cancel();
  // Drops the router (and its graph caches and mwm handles) when it is not in use: after the request in progress,
  // before the requests which come later.
  void DropRouter();

private:
  struct Job;
  void DropIfIdle(uint64_t generation);
  void DropNow();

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
// Car routes only for now: the detour model (motorway services, carriageways) and the category
// exclusions are for cars.
class AlongRouteSearch
{
public:
  using RunOnGuiFn = std::function<void(std::function<void()>)>;
  using RouterFactory = AlongRouteDetourRefiner::RouterFactory;

  // What AlongRouteSearch needs from the routing side: RoutingManager in the app.
  class RouteSource
  {
  public:
    virtual ~RouteSource() = default;
    // nullptr if there is no route to search along.
    virtual std::shared_ptr<search::along_route::RouteSnapshot const> GetRouteSnapshot() const = 0;
    virtual RouterFactory GetDetourRouterFactory() const = 0;
    // Identifies the kind of router GetDetourRouterFactory() makes. Not the routing options (avoid tolls...):
    // IndexRouter reads them from the settings for every route.
    virtual int GetRouterKey() const = 0;
    virtual bool IsCarRoute() const = 0;
    // True if |routeId| is the id of the route followed now.
    virtual bool IsCurrentRoute(uint64_t routeId) const = 0;
    virtual std::optional<double> GetDistanceAlongRoute() const = 0;
    virtual bool AddStopWhileNavigating(RouteMarkData && mark) = 0;
  };

  enum class Status
  {
    Ok,
    // The search ran out of time: the results are partial.
    TimedOut,
    // The search was cancelled from outside, e.g. by SearchAPI::CancelSearch(Mode::AlongRoute).
    Cancelled,
    // The route changed while searching: search again.
    RouteChanged,
  };

  struct Update
  {
    uint64_t m_requestId = 0;
    uint64_t m_routeId = 0;
    // The user's distance along the route the results were computed for. With
    // GetDistanceAlongRoute() it keeps "km ahead" current between searches.
    double m_fromDistM = 0.0;
    // Ordered by distance ahead, far-carriageway results last; one has m_best.
    std::vector<search::along_route::Result> m_results;
    Status m_status = Status::Ok;
    // True if the routed detours are still to come in another update. Every request ends with
    // exactly one update with m_refining == false, unless it is cancelled with Cancel() or by a
    // newer Search().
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
    // Only the final update, e.g. for car screens with template update quotas.
    bool m_onlyFinalUpdate = false;
    // Called on the GUI thread, and kept there: never copied to or destroyed on another thread.
    OnUpdate m_onUpdate;
  };

  AlongRouteSearch(SearchAPI & searchAPI, RoutingManager & routingManager, RunOnGuiFn runOnGui);
  AlongRouteSearch(SearchAPI & searchAPI, std::unique_ptr<RouteSource> routeSource, RunOnGuiFn runOnGui);
  ~AlongRouteSearch();

  // Starts a search along the followed (or planned) car route and cancels the previous one.
  // Returns the request id, or 0 if there is no car route to search along.
  uint64_t Search(Request request);
  // Cancels the request in progress. Its listener is not called any more.
  void Cancel();

  // The user's distance along the followed route now.
  std::optional<double> GetDistanceAlongRoute() const;

  // Adds |result| as a stop, without leaving navigation (RoutingManager::AddStopWhileNavigating()).
  // Returns false if the route can't be changed while following; then the caller adds the point
  // as in route planning. Areas (services, parking) are added at their centre, and the router
  // goes to the road nearest to it.
  bool AddStop(search::along_route::Result const & result);

  // A title for |result|: its name, else its brand, else its localized type.
  static std::string GetTitle(search::along_route::Result const & result);

  void OnMemoryWarning();
  // Maps were downloaded, updated or deleted: the detour router must not keep them open.
  void OnMapsChanged();

private:
  void OnSearchResults(uint64_t requestId, uint64_t routeId, search::along_route::Results const & results,
                       std::shared_ptr<search::along_route::Params const> const & params, bool refineDetours);
  // Calls the listener if |update| is for the current request, and drops the listener after the
  // final update.
  void Deliver(Update && update);

  SearchAPI & m_searchAPI;
  std::unique_ptr<RouteSource> m_routeSource;
  RunOnGuiFn m_runOnGui;
  // Tasks posted to the GUI thread check that the object still exists.
  std::shared_ptr<int> m_lifetime;
  uint64_t m_lastRequestId = 0;
  // The listener of the current request.
  OnUpdate m_onUpdate;
  bool m_onlyFinalUpdate = false;
  AlongRouteDetourRefiner m_refiner;
};

std::string DebugPrint(AlongRouteSearch::Status status);
