#pragma once

#include "indexer/feature_decl.hpp"

#include "geometry/point2d.hpp"
#include "geometry/rect2d.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

class DataSource;

namespace base
{
class Cancellable;
}  // namespace base

// Shortcut: search along the remaining route (fuel, EV charging, rest areas, food).
//
// The routing (GUI) thread copies the followed route into a RouteSnapshot. The snapshot is
// immutable, so it can be handed to the search thread and to the detour thread without sharing
// any routing object.
namespace search::along_route
{
// The kind of road of the route segment that ends at a route point.
enum class RoadClass : uint8_t
{
  Other,
  // A trunk road: often a dual carriageway with junctions, sometimes not.
  Trunk,
  // A motorway carriageway or a motorway link.
  Motorway,
  // A ferry: POIs next to it are not reachable from the route.
  Ferry,
};

std::string DebugPrint(RoadClass roadClass);

struct RoutePoint
{
  m2::PointD m_point;    // Mercator.
  double m_distM = 0.0;  // Distance from the route start to this point.
  double m_timeS = 0.0;  // ETA from the route start to this point.
  RoadClass m_roadClass = RoadClass::Other;
};

// A copy of the followed route, taken on the routing thread.
struct RouteSnapshot
{
  std::vector<RoutePoint> m_points;
  // The user's distance along the route when the snapshot was taken (0 when not navigating).
  double m_fromDistM = 0.0;
  // Id of the route the snapshot was taken from, to drop results of a replaced route.
  uint64_t m_routeId = 0;
};

// A polyline with a uniform grid over its segments. Projects a point onto the nearest part of the
// route, giving the distance and time along the route and the side of the road.
class RouteCorridor
{
public:
  enum class Side : uint8_t
  {
    Left,
    Right,
    On,
  };

  struct Projection
  {
    size_t m_segIdx = 0;  // Segment [m_segIdx, m_segIdx + 1].
    m2::PointD m_point;   // Closest point on the route.
    double m_distAlongM = 0.0;
    double m_timeAlongS = 0.0;
    double m_offsetM = 0.0;  // Straight-line distance from the route.
    Side m_side = Side::On;
    RoadClass m_roadClass = RoadClass::Other;
  };

  // |points| must have non-decreasing m_distM. |cellSizeM| is the grid step, about the largest
  // offset that will be queried.
  explicit RouteCorridor(std::vector<RoutePoint> points, double cellSizeM = 2000.0);

  // Returns the projection with the smallest offset among route parts between |minDistAlongM| and
  // |maxDistAlongM| from the start and at most |maxOffsetM| away. When the route passes the same
  // spot twice, the nearest pass wins and ties go to the earlier one. Returns nothing when the
  // nearest part of the route is a ferry.
  std::optional<Projection> Project(m2::PointD const & pt, double maxOffsetM, double minDistAlongM,
                                    double maxDistAlongM = std::numeric_limits<double>::max()) const;

  // Bounding rect of the route between the two distances, inflated by |inflateM|.
  m2::RectD GetSliceRect(double fromM, double toM, double inflateM) const;

  // The point and the time at |distM| along the route, and the route direction there.
  m2::PointD GetPointAtDist(double distM) const;
  double GetTimeAtDist(double distM) const;
  m2::PointD GetDirectionAtDist(double distM) const;
  // The distance along the route reached |timeS| after the route start.
  double GetDistAtTime(double timeS) const;

  double GetTotalDistM() const { return m_points.empty() ? 0.0 : m_points.back().m_distM; }
  std::vector<RoutePoint> const & GetPoints() const { return m_points; }

private:
  using CellKey = uint64_t;
  CellKey KeyOf(int64_t x, int64_t y) const;
  int64_t CellCoord(double v) const;

  std::vector<RoutePoint> m_points;
  double m_cellSize = 0.0;  // Mercator.
  std::unordered_map<CellKey, std::vector<uint32_t>> m_grid;
};

std::string DebugPrint(RouteCorridor::Side side);

struct DetourModel
{
  // Roads to a POI near the route are not straight.
  double m_tortuosity = 1.4;
  // Average speed on the access road to the POI and back.
  double m_accessSpeedMps = 40.0 / 3.6;
  // Leaving and rejoining a motorway through a junction (decelerate, ramps, merge). Towns by the
  // A9 routed at 2-4 times the estimate with 90 s.
  double m_motorwayExitPenaltyS = 150.0;
  // POIs this close to a motorway can be motorway services (direct slip road)...
  double m_servicesOffsetM = 350.0;
  // ...if they are this close to a highway=services or rest_area feature, or closer than
  // m_onCarriagewayOffsetM to the motorway. Others are in a town by the motorway, behind a junction.
  double m_servicesRadiusM = 600.0;
  double m_onCarriagewayOffsetM = 100.0;
  // Slowing down on the slip road into motorway services, parking and merging back. Services on
  // the A9 routed at 40-330 s, median 180 s.
  double m_servicesPenaltyS = 120.0;
  // A POI on the other carriageway is only reachable by turning around at the next junction.
  double m_farCarriagewayPenaltyS = 600.0;
};

// True if a POI with projection |proj| is motorway services: by a motorway, and either at a
// services or rest area (|nearServicesArea|) or right next to the carriageway.
bool IsMotorwayServices(RouteCorridor::Projection const & proj, bool nearServicesArea, DetourModel const & model = {});

// True if a POI with projection |proj| is motorway services on the carriageway the user can't
// reach directly (the left side in right-hand traffic).
bool IsOnFarCarriageway(RouteCorridor::Projection const & proj, bool leftHandTraffic, bool nearServicesArea,
                        DetourModel const & model = {});

// Cheap detour estimate: extra seconds to reach the POI and get back onto the route. The top
// results are refined later with real routing.
double EstimateDetourS(RouteCorridor::Projection const & proj, bool leftHandTraffic, bool nearServicesArea,
                       DetourModel const & model = {});

// What to look for. The UI binds these values.
enum class Category : uint8_t
{
  Fuel,
  EvCharging,
  // highway=services and highway=rest_area.
  RestArea,
  Toilets,
  Food,
  Parking,
  Count
};

std::string DebugPrint(Category category);

struct CategoryTypes
{
  std::vector<uint32_t> m_types;
  // A feature with one of these types (or their subtypes) is left out...
  std::vector<uint32_t> m_excludedTypes;
  // ...unless it also has one of these, e.g. a charger for bicycles and cars.
  std::vector<uint32_t> m_keptTypes;
};

// The classificator types of |category| and the subtypes to leave out: chargers only for
// bicycles, motorcycles or not for cars; private, no-access and customers-only parking; private
// toilets.
CategoryTypes GetCategoryTypes(Category category);

struct Params
{
  // Classificator types to look for. Subtypes match too (amenity-charging_station matches
  // amenity-charging_station-motorcar).
  std::vector<uint32_t> m_types;
  // Subtypes to drop, e.g. amenity-charging_station-bicycle, unless the feature also has one of
  // |m_keptTypes|, e.g. amenity-charging_station-motorcar. Subtypes of these match too.
  std::vector<uint32_t> m_excludedTypes;
  std::vector<uint32_t> m_keptTypes;

  double m_fromDistM = 0.0;    // The user's current distance along the route.
  double m_aheadM = 150000.0;  // How far ahead to look.
  // If positive, also stop at the point reached this many seconds ahead.
  double m_aheadS = 0.0;
  double m_maxOffsetM = 1500.0;          // Corridor half-width next to ordinary roads.
  double m_maxOffsetMotorwayM = 2500.0;  // Corridor half-width next to motorways and trunk roads.
  double m_maxDetourS = 15 * 60;         // Drop results with a larger estimated detour.
  size_t m_maxResults = 20;
  // The horizon is cut into this many bands, and the best m_maxResults / m_distanceBands results
  // of each band are kept first, so that results spread along the horizon.
  size_t m_distanceBands = 5;

  // Weight of "how far ahead" against detour time when ordering: with 0.1, a POI 10 minutes
  // further down the road costs as much as one extra minute of detour.
  double m_aheadTimeWeight = 0.1;

  DetourModel m_detour;
};

// Sets the types of |category| in |params|.
void SetCategory(Params & params, Category category);

struct Result
{
  FeatureID m_id;
  m2::PointD m_point;
  double m_distAlongM = 0.0;  // From the route start to the projection point.
  double m_timeAlongS = 0.0;
  double m_distAheadM = 0.0;  // From the user's position, along the route, to the projection point.
  double m_timeAheadS = 0.0;
  double m_offsetM = 0.0;
  // Extra time to go to the POI and back to the route: an estimate (see EstimateDetourS), or the
  // routed time when m_detourRefined is true.
  double m_detourS = 0.0;
  double m_estimatedDetourS = 0.0;
  bool m_detourRefined = false;
  RouteCorridor::Side m_side = RouteCorridor::Side::On;
  RoadClass m_roadClass = RoadClass::Other;  // Of the route next to the POI.
  // Motorway services on the carriageway the user can't reach directly. Cleared if routing finds
  // a short way there.
  bool m_farCarriageway = false;
  // At a highway=services or rest_area feature by the motorway, or right next to the carriageway.
  bool m_motorwayServices = false;
  bool m_leftHandTraffic = false;  // In the POI's mwm.
  double m_score = 0.0;            // Lower is better.
  bool m_best = false;             // The lowest score.

  // Details for the UI.
  uint32_t m_type = 0;  // The best classificator type, for the icon.
  std::string m_name;
  std::string m_brand;
  std::string m_openingHours;   // OSM opening_hours, not parsed.
  std::string m_chargeSockets;  // FMD_CHARGE_SOCKETS, e.g. "type2_combo|2|150;type2|4|22".
};

std::string DebugPrint(Result const & result);

struct Results
{
  enum class Status : uint8_t
  {
    Ok,
    // The search stopped before reading all mwms; the results are partial.
    TimedOut,
    Cancelled,
  };

  // Ordered by distance ahead; far-carriageway results after the others (see OrderResults).
  std::vector<Result> m_items;
  Status m_status = Status::Ok;
  // The corridor the results were found in, to refine detours against.
  std::shared_ptr<RouteCorridor const> m_corridor;
  double m_fromDistM = 0.0;
};

std::string DebugPrint(Results::Status status);

// Finds features of |params.m_types| in the corridor ahead of the user. Uses the search index per
// mwm, so it reads only features of the requested types. Results are ranked by score, trimmed to
// m_maxResults, filled with details and ordered with OrderResults().
Results SearchAlongRoute(DataSource const & dataSource, std::shared_ptr<RouteCorridor const> corridor,
                         Params const & params, base::Cancellable const & cancellable);

// Computes scores, drops results over the detour cap, and keeps m_maxResults results: first the
// best of each distance band between |fromDistM| and |toDistM|, then the best of the rest.
void RankResults(std::vector<Result> & results, Params const & params, double fromDistM = 0.0, double toDistM = 0.0);

// Merges results that are the same place: the same brand or name (e.g. a fuel station mapped as a
// node and as an area, or a services area mapped twice), at most |maxGapM| apart along the route, on
// the same side and carriageway. Keeps the best-scored one of each place, with the details it lacks
// (name, brand, opening hours, charge sockets, type) taken from the merged copies; m_score must be set
// (see RankResults). Results without a name and a brand are kept. Leaves the results in score order.
void MergeDuplicates(std::vector<Result> & results, double maxGapM = 250.0);

// Recomputes scores, marks the best result, and orders for display: by distance ahead, with
// far-carriageway results last.
void OrderResults(std::vector<Result> & results, Params const & params);

// Route points for refining the detour to |result| with real routing: from A, before the POI, to
// B, after it. Both lie on the route ahead of the user.
struct DetourLeg
{
  m2::PointD m_from;
  m2::PointD m_fromDirection;  // The route direction at A.
  m2::PointD m_to;
  double m_routeTimeS = 0.0;  // Time from A to B along the route.
  double m_routeDistM = 0.0;  // Distance from A to B along the route.
};

DetourLeg GetDetourLeg(RouteCorridor const & corridor, Result const & result, double fromDistM, double beforeM = 3000.0,
                       double afterM = 5000.0);
}  // namespace search::along_route
