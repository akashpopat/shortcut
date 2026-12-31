#import "MWMAlongRouteSearch.h"
#import "MWMRoutePoint+CPP.h"
#import "MWMRouter.h"

#include <CoreApi/Framework.h>

#include "map/along_route_search.hpp"

#include "search/along_route.hpp"

#include "indexer/classificator.hpp"

#include "platform/distance.hpp"
#include "platform/localization.hpp"

#include "geometry/mercator.hpp"

#include "3party/opening_hours/opening_hours.hpp"

#include <ctime>

namespace
{
namespace sar = search::along_route;

AlongRouteSearch & GetSearch()
{
  return GetFramework().GetAlongRouteSearch();
}

// Evaluates OSM opening_hours with the existing osmoh evaluator (as the search results do), at the time the user gets
// there. Like the search results, in the device time zone.
MWMAlongRouteOpenState GetOpenStateAtArrival(std::string const & openingHours, double timeAheadS)
{
  if (openingHours.empty())
    return MWMAlongRouteOpenStateUnknown;
  osmoh::OpeningHours const oh(openingHours);
  if (!oh.IsValid())
    return MWMAlongRouteOpenStateUnknown;
  if (oh.IsTwentyFourHours())
    return MWMAlongRouteOpenStateTwentyFourSeven;
  time_t const arrival = time(nullptr) + static_cast<time_t>(timeAheadS);
  switch (oh.GetInfo(arrival).state)
  {
  case osmoh::RuleState::Open: return MWMAlongRouteOpenStateOpen;
  case osmoh::RuleState::Closed: return MWMAlongRouteOpenStateClosed;
  case osmoh::RuleState::Unknown: return MWMAlongRouteOpenStateUnknown;
  }
  return MWMAlongRouteOpenStateUnknown;
}

NSString * ToNSString(std::string const & s)
{
  return @(s.c_str()) ?: @"";
}
}  // namespace

@interface MWMAlongRouteResult ()
- (instancetype)initWithResult:(sar::Result const &)result;
- (sar::Result const &)result;
@end

@interface MWMAlongRouteUpdate ()
- (instancetype)initWithUpdate:(AlongRouteSearch::Update const &)update;
@end

@implementation MWMAlongRouteResult
{
  sar::Result m_result;
}

- (instancetype)initWithResult:(sar::Result const &)result
{
  self = [super init];
  if (self)
  {
    m_result = result;
    _title = ToNSString(AlongRouteSearch::GetTitle(result));
    _typeName = result.m_type == 0
                  ? @""
                  : ToNSString(platform::GetLocalizedTypeName(classif().GetReadableObjectName(result.m_type)));
    auto const ll = mercator::ToLatLon(result.m_point);
    _coordinate = CLLocationCoordinate2DMake(ll.m_lat, ll.m_lon);
    _distAlongM = result.m_distAlongM;
    _distAheadM = result.m_distAheadM;
    _detourS = result.m_detourS;
    _detourRefined = result.m_detourRefined;
    _score = result.m_score;
    _farCarriageway = result.m_farCarriageway;
    _best = result.m_best;
    _openingHours = ToNSString(result.m_openingHours);
    _openState = GetOpenStateAtArrival(result.m_openingHours, result.m_timeAheadS);
    _chargeSockets = ToNSString(result.m_chargeSockets);
  }
  return self;
}

- (sar::Result const &)result
{
  return m_result;
}

- (double)distanceAheadForUserDistance:(double)userDistAlongM
{
  return userDistAlongM < 0 ? _distAheadM : _distAlongM - userDistAlongM;
}

- (BOOL)isSamePlaceAs:(MWMAlongRouteResult *)other
{
  return m_result.m_id == other.result.m_id;
}

@end

@implementation MWMAlongRouteUpdate

- (instancetype)initWithUpdate:(AlongRouteSearch::Update const &)update
{
  self = [super init];
  if (self)
  {
    _requestId = update.m_requestId;
    _status = static_cast<MWMAlongRouteStatus>(update.m_status);
    _refining = update.m_refining;
    NSMutableArray<MWMAlongRouteResult *> * results = [NSMutableArray arrayWithCapacity:update.m_results.size()];
    for (auto const & r : update.m_results)
      [results addObject:[[MWMAlongRouteResult alloc] initWithResult:r]];
    _results = results;
  }
  return self;
}

@end

@implementation MWMAlongRouteSearch

+ (uint64_t)searchCategory:(MWMAlongRouteCategory)category onUpdate:(MWMAlongRouteUpdateBlock)onUpdate
{
  AlongRouteSearch::Request request;
  request.m_category = static_cast<sar::Category>(category);
  // The core calls it on the main thread and drops it after the final update or a newer search.
  MWMAlongRouteUpdateBlock block = [onUpdate copy];
  request.m_onUpdate = [block](AlongRouteSearch::Update const & update)
  { block([[MWMAlongRouteUpdate alloc] initWithUpdate:update]); };
  return GetSearch().Search(std::move(request));
}

+ (void)cancel
{
  GetSearch().Cancel();
}

+ (double)distanceAlongRoute
{
  auto const dist = GetSearch().GetDistanceAlongRoute();
  return dist ? *dist : -1.0;
}

+ (BOOL)isAvailable
{
  return [MWMRouter isOnRoute] && [MWMRouter type] == MWMRouterTypeVehicle;
}

+ (BOOL)addStop:(MWMAlongRouteResult *)result
{
  return GetSearch().AddStop(result.result);
}

+ (void)addStopAndRebuild:(MWMAlongRouteResult *)result
{
  // As MWMPlacePageManager's setRouterByMode: the results come from a car route.
  if ([MWMRouter type] != MWMRouterTypeVehicle)
    [MWMRouter setType:MWMRouterTypeVehicle];
  MWMRoutePoint * point = [[MWMRoutePoint alloc] initWithPoint:result.result.m_point
                                                         title:result.title
                                                      subtitle:result.typeName
                                                          type:MWMRoutePointTypeIntermediate
                                             intermediateIndex:0];
  [MWMRouter addPointAndRebuild:point];
}

+ (NSInteger)stopIndexForResult:(MWMAlongRouteResult *)result
{
  for (auto const & mark : GetFramework().GetRoutingManager().GetRoutePoints())
    if (mark.m_pointType == RouteMarkType::Intermediate &&
        mark.m_position.EqualDxDy(result.result.m_point, mercator::kPointEqualityEps))
      return static_cast<NSInteger>(mark.m_intermediateIndex);
  return -1;
}

+ (BOOL)removeStopAtIndex:(NSInteger)index
{
  if (index < 0)
    return NO;
  return GetFramework().GetRoutingManager().RemoveStopWhileNavigating(RouteMarkType::Intermediate,
                                                                      static_cast<size_t>(index));
}

+ (void)showPlace:(MWMAlongRouteResult *)result
{
  if (result.result.m_id.IsValid())
    GetFramework().ShowFeature(result.result.m_id);
}

+ (NSString *)formattedDistance:(double)meters
{
  return ToNSString(platform::Distance::CreateFormatted(meters).ToString());
}

@end
