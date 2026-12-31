#include "search/along_route.hpp"

#include "search/cancel_exception.hpp"
#include "search/categories_cache.hpp"
#include "search/cbv.hpp"
#include "search/mwm_context.hpp"

#include "indexer/classificator.hpp"
#include "indexer/data_source.hpp"
#include "indexer/feature.hpp"
#include "indexer/feature_algo.hpp"
#include "indexer/feature_data.hpp"
#include "indexer/feature_meta.hpp"

#include "geometry/mercator.hpp"
#include "geometry/parametrized_segment.hpp"

#include "base/assert.hpp"
#include "base/cancellable.hpp"
#include "base/stl_helpers.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace search::along_route
{
namespace
{
m2::RectD InflateMeters(m2::RectD const & rect, double meters)
{
  m2::RectD r = rect;
  // Inflate around each corner; the corner nearer to a pole gives the widest longitude span.
  r.Add(mercator::RectByCenterXYAndSizeInMeters(rect.LeftBottom(), meters));
  r.Add(mercator::RectByCenterXYAndSizeInMeters(rect.RightTop(), meters));
  r.Add(mercator::RectByCenterXYAndSizeInMeters(rect.LeftTop(), meters));
  r.Add(mercator::RectByCenterXYAndSizeInMeters(rect.RightBottom(), meters));
  return r;
}

// Index of the last point with m_distM <= distM.
size_t PointIdxAtDist(std::vector<RoutePoint> const & points, double distM)
{
  auto const it = std::upper_bound(points.begin(), points.end(), distM,
                                   [](double d, RoutePoint const & p) { return d < p.m_distM; });
  if (it == points.begin())
    return 0;
  return static_cast<size_t>(std::distance(points.begin(), it)) - 1;
}

bool IsMotorwayLike(RoadClass roadClass)
{
  return roadClass == RoadClass::Motorway || roadClass == RoadClass::Trunk;
}

RouteCorridor::Side ReachableSide(bool leftHandTraffic)
{
  return leftHandTraffic ? RouteCorridor::Side::Left : RouteCorridor::Side::Right;
}

void FillDetails(FeatureType & ft, Result & r)
{
  feature::TypesHolder types(ft);
  types.SortBySpec();
  r.m_type = types.GetBestType();

  auto const name = ft.GetTranslatedName();
  if (name.m_primary)
    r.m_name = *name.m_primary;
  r.m_brand = std::string(ft.GetMetadata(feature::Metadata::FMD_BRAND));
  r.m_openingHours = std::string(ft.GetMetadata(feature::Metadata::FMD_OPEN_HOURS));
  r.m_chargeSockets = std::string(ft.GetMetadata(feature::Metadata::FMD_CHARGE_SOCKETS));
}
}  // namespace

std::string DebugPrint(RoadClass roadClass)
{
  switch (roadClass)
  {
  case RoadClass::Other: return "Other";
  case RoadClass::Trunk: return "Trunk";
  case RoadClass::Motorway: return "Motorway";
  case RoadClass::Ferry: return "Ferry";
  }
  UNREACHABLE();
}

// RouteCorridor -----------------------------------------------------------------------------------
RouteCorridor::RouteCorridor(std::vector<RoutePoint> points, double cellSizeM)
  : m_points(std::move(points))
  , m_cellSize(mercator::MetersToMercator(std::max(cellSizeM, 100.0)))
{
  for (size_t i = 0; i + 1 < m_points.size(); ++i)
  {
    m2::RectD r;
    r.Add(m_points[i].m_point);
    r.Add(m_points[i + 1].m_point);
    int64_t const x0 = CellCoord(r.minX()), x1 = CellCoord(r.maxX());
    int64_t const y0 = CellCoord(r.minY()), y1 = CellCoord(r.maxY());
    for (int64_t x = x0; x <= x1; ++x)
      for (int64_t y = y0; y <= y1; ++y)
        m_grid[KeyOf(x, y)].push_back(static_cast<uint32_t>(i));
  }
}

int64_t RouteCorridor::CellCoord(double v) const
{
  return static_cast<int64_t>(std::floor(v / m_cellSize));
}

RouteCorridor::CellKey RouteCorridor::KeyOf(int64_t x, int64_t y) const
{
  return (static_cast<uint64_t>(static_cast<uint32_t>(x)) << 32) | static_cast<uint32_t>(y);
}

std::optional<RouteCorridor::Projection> RouteCorridor::Project(m2::PointD const & pt, double maxOffsetM,
                                                                double minDistAlongM, double maxDistAlongM) const
{
  if (m_points.size() < 2)
    return {};

  m2::RectD const query = mercator::RectByCenterXYAndSizeInMeters(pt, maxOffsetM);
  int64_t const x0 = CellCoord(query.minX()), x1 = CellCoord(query.maxX());
  int64_t const y0 = CellCoord(query.minY()), y1 = CellCoord(query.maxY());

  std::vector<uint32_t> segs;
  for (int64_t x = x0; x <= x1; ++x)
  {
    for (int64_t y = y0; y <= y1; ++y)
    {
      auto const it = m_grid.find(KeyOf(x, y));
      if (it != m_grid.end())
        segs.insert(segs.end(), it->second.begin(), it->second.end());
    }
  }
  base::SortUnique(segs);

  std::optional<Projection> best;
  for (uint32_t const i : segs)
  {
    auto const & a = m_points[i];
    auto const & b = m_points[i + 1];
    if (b.m_distM < minDistAlongM || a.m_distM > maxDistAlongM)
      continue;

    // A point before the start of a segment belongs to the previous segment. Without this, a POI
    // just behind the user would snap to the start of the next segment and count as "ahead".
    m2::PointD const ab = b.m_point - a.m_point;
    if (i > 0 && m2::DotProduct(pt - a.m_point, ab) < 0.0)
      continue;
    // Likewise, a point past the end of a segment and past the start of the next one belongs to
    // the next one (and is dropped with it when it lies beyond the horizon). At the outside of a
    // bend, a point is past one and before the other, and stays with this one.
    if (i + 2 < m_points.size() && m2::DotProduct(pt - b.m_point, ab) > 0.0 &&
        m2::DotProduct(pt - b.m_point, m_points[i + 2].m_point - b.m_point) > 0.0)
    {
      continue;
    }

    m2::ParametrizedSegment<m2::PointD> const seg(a.m_point, b.m_point);
    m2::PointD const proj = seg.ClosestPointTo(pt);
    double const offsetM = mercator::DistanceOnEarth(pt, proj);
    if (offsetM > maxOffsetM)
      continue;

    double const segLenM = b.m_distM - a.m_distM;
    double const fromA = std::min(mercator::DistanceOnEarth(a.m_point, proj), segLenM);
    double const distAlongM = a.m_distM + fromA;
    if (distAlongM < minDistAlongM || distAlongM > maxDistAlongM)
      continue;  // Behind the user, or beyond the horizon, on this segment.

    // Passes less than a metre apart (out and back on the same road) count as equally near.
    double constexpr kSameOffsetM = 1.0;
    if (best && (offsetM > best->m_offsetM + kSameOffsetM ||
                 (offsetM >= best->m_offsetM - kSameOffsetM && distAlongM >= best->m_distAlongM)))
      continue;

    Projection p;
    p.m_segIdx = i;
    p.m_point = proj;
    p.m_offsetM = offsetM;
    p.m_distAlongM = distAlongM;
    double const k = segLenM > 0.0 ? fromA / segLenM : 0.0;
    p.m_timeAlongS = a.m_timeS + k * (b.m_timeS - a.m_timeS);
    p.m_roadClass = b.m_roadClass;

    // Mercator y grows northwards, so a positive cross product means "left of the direction of travel".
    double const cross = m2::CrossProduct(ab, pt - a.m_point);
    if (offsetM < 1.0)
      p.m_side = Side::On;
    else
      p.m_side = cross > 0.0 ? Side::Left : Side::Right;
    best = p;
  }

  // Nothing next to a ferry is reachable from the route.
  if (best && best->m_roadClass == RoadClass::Ferry)
    return {};
  return best;
}

m2::RectD RouteCorridor::GetSliceRect(double fromM, double toM, double inflateM) const
{
  m2::RectD r;
  if (m_points.empty())
    return r;
  size_t const i0 = PointIdxAtDist(m_points, fromM);
  size_t const i1 = std::min(PointIdxAtDist(m_points, toM) + 1, m_points.size() - 1);
  for (size_t i = i0; i <= i1; ++i)
    r.Add(m_points[i].m_point);
  return InflateMeters(r, inflateM);
}

m2::PointD RouteCorridor::GetPointAtDist(double distM) const
{
  if (m_points.empty())
    return {};
  size_t const i = PointIdxAtDist(m_points, distM);
  if (i + 1 >= m_points.size())
    return m_points.back().m_point;
  auto const & a = m_points[i];
  auto const & b = m_points[i + 1];
  double const len = b.m_distM - a.m_distM;
  double const k = len > 0.0 ? std::clamp((distM - a.m_distM) / len, 0.0, 1.0) : 0.0;
  return a.m_point + (b.m_point - a.m_point) * k;
}

double RouteCorridor::GetTimeAtDist(double distM) const
{
  if (m_points.empty())
    return 0.0;
  size_t const i = PointIdxAtDist(m_points, distM);
  if (i + 1 >= m_points.size())
    return m_points.back().m_timeS;
  auto const & a = m_points[i];
  auto const & b = m_points[i + 1];
  double const len = b.m_distM - a.m_distM;
  double const k = len > 0.0 ? std::clamp((distM - a.m_distM) / len, 0.0, 1.0) : 0.0;
  return a.m_timeS + k * (b.m_timeS - a.m_timeS);
}

m2::PointD RouteCorridor::GetDirectionAtDist(double distM) const
{
  if (m_points.size() < 2)
    return {};
  size_t i = std::min(PointIdxAtDist(m_points, distM), m_points.size() - 2);
  // Skip zero-length segments.
  while (i + 2 < m_points.size() && m_points[i + 1].m_point.EqualDxDy(m_points[i].m_point, 1e-9))
    ++i;
  return m_points[i + 1].m_point - m_points[i].m_point;
}

double RouteCorridor::GetDistAtTime(double timeS) const
{
  if (m_points.empty())
    return 0.0;
  auto const it = std::upper_bound(m_points.begin(), m_points.end(), timeS,
                                   [](double t, RoutePoint const & p) { return t < p.m_timeS; });
  if (it == m_points.begin())
    return m_points.front().m_distM;
  if (it == m_points.end())
    return m_points.back().m_distM;
  auto const & b = *it;
  auto const & a = *(it - 1);
  double const dt = b.m_timeS - a.m_timeS;
  double const k = dt > 0.0 ? std::clamp((timeS - a.m_timeS) / dt, 0.0, 1.0) : 0.0;
  return a.m_distM + k * (b.m_distM - a.m_distM);
}

std::string DebugPrint(RouteCorridor::Side side)
{
  switch (side)
  {
  case RouteCorridor::Side::Left: return "Left";
  case RouteCorridor::Side::Right: return "Right";
  case RouteCorridor::Side::On: return "On";
  }
  UNREACHABLE();
}

// Detour ------------------------------------------------------------------------------------------
bool IsMotorwayServices(RouteCorridor::Projection const & proj, bool nearServicesArea, DetourModel const & model)
{
  return IsMotorwayLike(proj.m_roadClass) && proj.m_offsetM <= model.m_servicesOffsetM &&
         (nearServicesArea || proj.m_offsetM <= model.m_onCarriagewayOffsetM);
}

bool IsOnFarCarriageway(RouteCorridor::Projection const & proj, bool leftHandTraffic, bool nearServicesArea,
                        DetourModel const & model)
{
  // Only motorways are reliably dual carriageways: a trunk road can be a single carriageway,
  // where the other side is reachable. Refinement finds the real cost on dual-carriageway trunks.
  return proj.m_roadClass == RoadClass::Motorway && IsMotorwayServices(proj, nearServicesArea, model) &&
         proj.m_side != RouteCorridor::Side::On && proj.m_side != ReachableSide(leftHandTraffic);
}

double EstimateDetourS(RouteCorridor::Projection const & proj, bool leftHandTraffic, bool nearServicesArea,
                       DetourModel const & model)
{
  double const accessS = 2.0 * proj.m_offsetM * model.m_tortuosity / model.m_accessSpeedMps;
  if (!IsMotorwayLike(proj.m_roadClass))
    return accessS;

  if (IsMotorwayServices(proj, nearServicesArea, model))
  {
    // Motorway services hang off one carriageway. On the far side, the user must drive to the next
    // junction, turn around, and later come back.
    if (IsOnFarCarriageway(proj, leftHandTraffic, nearServicesArea, model))
      return accessS + model.m_servicesPenaltyS + model.m_farCarriagewayPenaltyS;
    return accessS + model.m_servicesPenaltyS;
  }

  // Not at services: leave at a junction and come back (both sides are reachable from a junction).
  return accessS + model.m_motorwayExitPenaltyS;
}

// Categories --------------------------------------------------------------------------------------
std::string DebugPrint(Category category)
{
  switch (category)
  {
  case Category::Fuel: return "Fuel";
  case Category::EvCharging: return "EvCharging";
  case Category::RestArea: return "RestArea";
  case Category::Toilets: return "Toilets";
  case Category::Food: return "Food";
  case Category::Parking: return "Parking";
  case Category::Count: return "Count";
  }
  UNREACHABLE();
}

CategoryTypes GetCategoryTypes(Category category)
{
  auto const & c = classif();
  CategoryTypes result;
  auto const add = [&c](std::vector<uint32_t> & out, std::vector<std::string_view> const & path)
  { out.push_back(c.GetTypeByPath(path)); };

  switch (category)
  {
  case Category::Fuel: add(result.m_types, {"amenity", "fuel"}); break;
  case Category::EvCharging:
    add(result.m_types, {"amenity", "charging_station"});
    // Chargers for bicycles or motorcycles only, or not for cars (motorcar=no). A station tagged
    // bicycle=yes and motorcar=yes has both subtypes and stays. "small" doesn't keep a charger:
    // every charger without a capacity tag has it, bicycle ones too.
    add(result.m_excludedTypes, {"amenity", "charging_station", "bicycle"});
    add(result.m_excludedTypes, {"amenity", "charging_station", "motorcycle"});
    add(result.m_excludedTypes, {"amenity", "charging_station", "carless"});
    add(result.m_keptTypes, {"amenity", "charging_station", "motorcar"});
    break;
  case Category::RestArea:
    add(result.m_types, {"highway", "services"});
    add(result.m_types, {"highway", "rest_area"});
    break;
  case Category::Toilets:
    add(result.m_types, {"amenity", "toilets"});
    add(result.m_excludedTypes, {"amenity", "toilets", "private"});
    break;
  case Category::Food:
    add(result.m_types, {"amenity", "restaurant"});
    add(result.m_types, {"amenity", "fast_food"});
    add(result.m_types, {"amenity", "cafe"});
    add(result.m_types, {"amenity", "food_court"});
    break;
  case Category::Parking:
    add(result.m_types, {"amenity", "parking"});
    add(result.m_excludedTypes, {"amenity", "parking", "private"});
    add(result.m_excludedTypes, {"amenity", "parking", "no-access"});
    add(result.m_excludedTypes, {"amenity", "parking", "customers"});
    add(result.m_excludedTypes, {"amenity", "parking", "underground", "private"});
    add(result.m_excludedTypes, {"amenity", "parking", "street_side", "private"});
    add(result.m_excludedTypes, {"amenity", "parking", "lane", "private"});
    break;
  case Category::Count: CHECK(false, ()); break;
  }
  return result;
}

void SetCategory(Params & params, Category category)
{
  auto types = GetCategoryTypes(category);
  params.m_types = std::move(types.m_types);
  params.m_excludedTypes = std::move(types.m_excludedTypes);
  params.m_keptTypes = std::move(types.m_keptTypes);
}

// Ranking -----------------------------------------------------------------------------------------
std::string DebugPrint(Result const & r)
{
  std::ostringstream os;
  os << "Result [ " << r.m_name << (r.m_brand.empty() ? "" : " (" + r.m_brand + ")") << ", "
     << static_cast<int>(r.m_distAheadM / 100) / 10.0 << " km ahead, " << static_cast<int>(r.m_timeAheadS / 60)
     << " min, offset " << static_cast<int>(r.m_offsetM) << " m, " << DebugPrint(r.m_side) << ", "
     << DebugPrint(r.m_roadClass) << ", detour " << static_cast<int>(r.m_detourS) << " s"
     << (r.m_detourRefined ? " (routed, estimate " + std::to_string(static_cast<int>(r.m_estimatedDetourS)) + " s)"
                           : " (estimated)")
     << (r.m_motorwayServices ? ", services" : "") << (r.m_farCarriageway ? ", far carriageway" : "")
     << (r.m_best ? ", best" : "") << " ]";
  return os.str();
}

std::string DebugPrint(Results::Status status)
{
  switch (status)
  {
  case Results::Status::Ok: return "Ok";
  case Results::Status::TimedOut: return "TimedOut";
  case Results::Status::Cancelled: return "Cancelled";
  }
  UNREACHABLE();
}

void RankResults(std::vector<Result> & results, Params const & params, double fromDistM, double toDistM)
{
  base::EraseIf(results, [&](Result const & r) { return r.m_detourS > params.m_maxDetourS; });
  for (auto & r : results)
    r.m_score = r.m_detourS + params.m_aheadTimeWeight * r.m_timeAheadS;
  auto const better = [](Result const & a, Result const & b)
  {
    if (a.m_score != b.m_score)
      return a.m_score < b.m_score;
    return a.m_distAheadM < b.m_distAheadM;
  };
  std::sort(results.begin(), results.end(), better);
  if (results.size() <= params.m_maxResults)
    return;

  // The best few of each distance band first, so that the results don't all bunch up near the
  // user, then the best of the rest.
  size_t const bands = std::max<size_t>(params.m_distanceBands, 1);
  size_t const perBand = params.m_maxResults / bands;
  double const bandM = (toDistM - fromDistM) / bands;
  std::vector<Result> kept;
  std::vector<Result> rest;
  if (perBand > 0 && bandM > 0.0)
  {
    std::vector<size_t> counts(bands, 0);
    for (auto & r : results)
    {
      auto const band = std::min(static_cast<size_t>(std::max(0.0, r.m_distAlongM - fromDistM) / bandM), bands - 1);
      if (counts[band] < perBand)
      {
        ++counts[band];
        kept.push_back(std::move(r));
      }
      else
      {
        rest.push_back(std::move(r));
      }
    }
  }
  else
  {
    rest = std::move(results);
  }
  for (auto & r : rest)
  {
    if (kept.size() >= params.m_maxResults)
      break;
    kept.push_back(std::move(r));
  }
  std::sort(kept.begin(), kept.end(), better);
  results = std::move(kept);
}

void MergeDuplicates(std::vector<Result> & results, double maxGapM)
{
  std::stable_sort(results.begin(), results.end(), [](Result const & a, Result const & b)
  {
    if (a.m_score != b.m_score)
      return a.m_score < b.m_score;
    return a.m_distAheadM < b.m_distAheadM;
  });
  auto const samePlace = [maxGapM](Result const & a, Result const & b)
  {
    bool const sameTitle =
        (!a.m_brand.empty() && a.m_brand == b.m_brand) || (!a.m_name.empty() && a.m_name == b.m_name);
    return sameTitle && std::abs(a.m_distAlongM - b.m_distAlongM) <= maxGapM && a.m_side == b.m_side &&
           a.m_farCarriageway == b.m_farCarriageway;
  };
  std::vector<Result> kept;
  kept.reserve(results.size());
  auto const fillIfEmpty = [](std::string & to, std::string & from)
  {
    if (to.empty())
      to = std::move(from);
  };
  for (auto & r : results)
  {
    auto const it = std::find_if(kept.begin(), kept.end(), [&](Result const & k) { return samePlace(k, r); });
    if (it == kept.end())
    {
      kept.push_back(std::move(r));
      continue;
    }
    // The node and the area of one place often carry different tags: keep what the kept copy lacks.
    fillIfEmpty(it->m_name, r.m_name);
    fillIfEmpty(it->m_brand, r.m_brand);
    fillIfEmpty(it->m_openingHours, r.m_openingHours);
    fillIfEmpty(it->m_chargeSockets, r.m_chargeSockets);
    if (it->m_type == 0)
      it->m_type = r.m_type;
  }
  results = std::move(kept);
}

void OrderResults(std::vector<Result> & results, Params const & params)
{
  Result * best = nullptr;
  for (auto & r : results)
  {
    r.m_score = r.m_detourS + params.m_aheadTimeWeight * r.m_timeAheadS;
    r.m_best = false;
    if (r.m_farCarriageway)
      continue;
    if (!best || r.m_score < best->m_score || (r.m_score == best->m_score && r.m_distAheadM < best->m_distAheadM))
      best = &r;
  }
  if (best)
    best->m_best = true;

  std::stable_sort(results.begin(), results.end(), [](Result const & a, Result const & b)
  {
    if (a.m_farCarriageway != b.m_farCarriageway)
      return !a.m_farCarriageway;
    return a.m_distAheadM < b.m_distAheadM;
  });
}

DetourLeg GetDetourLeg(RouteCorridor const & corridor, Result const & result, double fromDistM, double beforeM,
                       double afterM)
{
  double const fromM = std::min(std::max(fromDistM, result.m_distAlongM - beforeM), result.m_distAlongM);
  double const toM = std::min(result.m_distAlongM + afterM, corridor.GetTotalDistM());
  DetourLeg leg;
  leg.m_from = corridor.GetPointAtDist(fromM);
  leg.m_fromDirection = corridor.GetDirectionAtDist(fromM);
  leg.m_to = corridor.GetPointAtDist(toM);
  leg.m_routeTimeS = corridor.GetTimeAtDist(toM) - corridor.GetTimeAtDist(fromM);
  leg.m_routeDistM = toM - fromM;
  return leg;
}

// Search ------------------------------------------------------------------------------------------
Results SearchAlongRoute(DataSource const & dataSource, std::shared_ptr<RouteCorridor const> corridorPtr,
                         Params const & params, base::Cancellable const & cancellable)
{
  Results results;
  results.m_corridor = corridorPtr;
  results.m_fromDistM = params.m_fromDistM;
  if (!corridorPtr || corridorPtr->GetPoints().size() < 2 || params.m_types.empty())
    return results;
  auto const & corridor = *corridorPtr;
  auto & items = results.m_items;

  double const fromM = params.m_fromDistM;
  double const fromTimeS = corridor.GetTimeAtDist(fromM);
  double toM = std::min(fromM + params.m_aheadM, corridor.GetTotalDistM());
  if (params.m_aheadS > 0.0)
    toM = std::min(toM, corridor.GetDistAtTime(fromTimeS + params.m_aheadS));
  if (toM <= fromM)
    return results;

  double const maxOffsetM = std::max(params.m_maxOffsetM, params.m_maxOffsetMotorwayM);
  m2::RectD const slice = corridor.GetSliceRect(fromM, toM, maxOffsetM);

  // Mwms in the order the route meets them, so that a timeout leaves the results nearest ahead.
  std::vector<std::shared_ptr<MwmInfo>> allInfos;
  dataSource.GetMwmsInfo(allInfos);
  std::vector<std::pair<size_t, std::shared_ptr<MwmInfo>>> infos;
  {
    auto const & points = corridor.GetPoints();
    size_t const i0 = PointIdxAtDist(points, fromM);
    size_t const i1 = std::min(PointIdxAtDist(points, toM) + 1, points.size() - 1);
    for (auto & info : allInfos)
    {
      if (info->GetType() != MwmInfo::COUNTRY || !slice.IsIntersect(info->m_bordersRect))
        continue;
      // The first route point near the mwm; mwms only near the end of the slice come last.
      m2::RectD const near = InflateMeters(info->m_bordersRect, maxOffsetM);
      size_t first = i1 + 1;
      for (size_t i = i0; i <= i1; ++i)
      {
        if (near.IsPointInside(points[i].m_point))
        {
          first = i;
          break;
        }
      }
      infos.emplace_back(first, std::move(info));
    }
    std::stable_sort(infos.begin(), infos.end(), [](auto const & a, auto const & b) { return a.first < b.first; });
  }

  CategoriesCache cache(params.m_types, cancellable);
  // Motorway services and rest areas, to tell services from a town by the motorway.
  CategoriesCache servicesCache(GetCategoryTypes(Category::RestArea).m_types, cancellable);

  // True if one of |types| is one of |roots| or below it.
  auto const inSubtrees = [](feature::TypesHolder const & types, std::vector<uint32_t> const & roots)
  {
    for (uint32_t const t : types)
    {
      for (uint32_t const root : roots)
      {
        uint32_t truncated = t;
        ftype::TruncValue(truncated, ftype::GetLevel(root));
        if (truncated == root)
          return true;
      }
    }
    return false;
  };

  auto const updateStatus = [&]()
  {
    if (!cancellable.IsCancelled())
      return false;
    results.m_status = cancellable.CancellationStatus() == base::Cancellable::Status::DeadlineExceeded
                         ? Results::Status::TimedOut
                         : Results::Status::Cancelled;
    return true;
  };

  for (auto const & [firstPoint, info] : infos)
  {
    if (updateStatus())
      break;

    auto handle = dataSource.GetMwmHandleById(MwmSet::MwmId(info));
    if (!handle.IsAlive() || !handle.GetValue()->HasSearchIndex())
      continue;

    bool const leftHandTraffic = info->GetRegionData().Get(feature::RegionData::RD_DRIVING) == "l";
    MwmContext context(std::move(handle));

    auto const getCenter = [&context](uint32_t index, m2::PointD & center)
    {
      if (context.GetCenter(index, center))
        return true;
      // Not in the table, e.g. created in the editor.
      auto ft = context.GetFeature(index);
      if (!ft)
        return false;
      center = feature::GetCenter(*ft);
      return true;
    };

    try
    {
      // Services and rest areas by the route in this mwm, looked up when first needed.
      std::optional<std::vector<m2::PointD>> servicesAreas;
      auto const isNearServicesArea = [&](m2::PointD const & pt)
      {
        if (!servicesAreas)
        {
          servicesAreas.emplace();
          servicesCache.Get(context).ForEach([&](uint64_t bit)
          {
            m2::PointD center;
            if (getCenter(static_cast<uint32_t>(bit), center) && slice.IsPointInside(center))
              servicesAreas->push_back(center);
          });
        }
        for (auto const & area : *servicesAreas)
          if (mercator::DistanceOnEarth(area, pt) <= params.m_detour.m_servicesRadiusM)
            return true;
        return false;
      };

      // Features of the requested types in this mwm, from the search index. Their centers come
      // from the centers table, so only the features in the corridor are read.
      CBV const features = cache.Get(context);
      features.ForEach([&](uint64_t bit)
      {
        BailIfCancelled(cancellable);
        auto const index = static_cast<uint32_t>(bit);
        m2::PointD center;
        if (!getCenter(index, center) || !slice.IsPointInside(center))
          return;

        auto const proj = corridor.Project(center, maxOffsetM, fromM, toM);
        if (!proj)
          return;
        if (proj->m_offsetM > (IsMotorwayLike(proj->m_roadClass) ? params.m_maxOffsetMotorwayM : params.m_maxOffsetM))
          return;

        if (!params.m_excludedTypes.empty())
        {
          auto ft = context.GetFeature(index);
          if (!ft)
            return;
          feature::TypesHolder const types(*ft);
          if (inSubtrees(types, params.m_excludedTypes) && !inSubtrees(types, params.m_keptTypes))
            return;
        }

        bool const nearServicesArea = IsMotorwayLike(proj->m_roadClass) &&
                                      proj->m_offsetM <= params.m_detour.m_servicesOffsetM &&
                                      isNearServicesArea(center);

        Result r;
        r.m_id = FeatureID(context.GetId(), index);
        r.m_point = center;
        r.m_distAlongM = proj->m_distAlongM;
        r.m_timeAlongS = proj->m_timeAlongS;
        r.m_distAheadM = proj->m_distAlongM - fromM;
        r.m_timeAheadS = std::max(0.0, proj->m_timeAlongS - fromTimeS);
        r.m_offsetM = proj->m_offsetM;
        r.m_side = proj->m_side;
        r.m_roadClass = proj->m_roadClass;
        r.m_leftHandTraffic = leftHandTraffic;
        r.m_motorwayServices = IsMotorwayServices(*proj, nearServicesArea, params.m_detour);
        r.m_detourS = EstimateDetourS(*proj, leftHandTraffic, nearServicesArea, params.m_detour);
        r.m_estimatedDetourS = r.m_detourS;
        r.m_farCarriageway = IsOnFarCarriageway(*proj, leftHandTraffic, nearServicesArea, params.m_detour);
        items.push_back(std::move(r));
      });
    }
    catch (CancelException const &)
    {
      updateStatus();
      break;
    }
  }

  if (results.m_status == Results::Status::Cancelled)
  {
    items.clear();
    return results;
  }

  RankResults(items, params, fromM, toM);

  // Details for the kept results only.
  for (auto & r : items)
  {
    FeaturesLoaderGuard guard(dataSource, r.m_id.m_mwmId);
    if (auto ft = guard.GetFeatureByIndex(r.m_id.m_index))
      FillDetails(*ft, r);
  }
  // Names and brands are known only now. Before the detours are refined, so that one place doesn't
  // take several refined slots or rows.
  MergeDuplicates(items);

  OrderResults(items, params);
  return results;
}
}  // namespace search::along_route
