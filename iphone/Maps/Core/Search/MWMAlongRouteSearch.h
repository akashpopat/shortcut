#import <CoreLocation/CoreLocation.h>
#import <Foundation/Foundation.h>

NS_ASSUME_NONNULL_BEGIN

// Shortcut: search along the followed car route and add a result as a stop without leaving navigation (#359).
// Main thread only.

// The values of search::along_route::Category.
typedef NS_ENUM(NSInteger, MWMAlongRouteCategory) {
  MWMAlongRouteCategoryFuel,
  MWMAlongRouteCategoryEvCharging,
  MWMAlongRouteCategoryRestArea,
  MWMAlongRouteCategoryToilets,
  MWMAlongRouteCategoryFood,
  MWMAlongRouteCategoryParking
};

// The values of AlongRouteSearch::Status.
typedef NS_ENUM(NSInteger, MWMAlongRouteStatus) {
  MWMAlongRouteStatusOk,
  // The search ran out of time: the results are partial.
  MWMAlongRouteStatusTimedOut,
  MWMAlongRouteStatusCancelled,
  // The route changed while searching: search again.
  MWMAlongRouteStatusRouteChanged
};

typedef NS_ENUM(NSInteger, MWMAlongRouteOpenState) {
  MWMAlongRouteOpenStateUnknown,
  // Open or closed when the user gets there, by OSM opening_hours.
  MWMAlongRouteOpenStateOpen,
  MWMAlongRouteOpenStateClosed,
  MWMAlongRouteOpenStateTwentyFourSeven
};

@interface MWMAlongRouteResult : NSObject

// The name, else the brand, else the localized type.
@property(nonatomic, readonly) NSString * title;
// The localized type, e.g. "Gas Station".
@property(nonatomic, readonly) NSString * typeName;
@property(nonatomic, readonly) CLLocationCoordinate2D coordinate;
// From the route start to the point of the route next to the place.
@property(nonatomic, readonly) double distAlongM;
// From the user, along the route, when the search ran.
@property(nonatomic, readonly) double distAheadM;
// Extra time to go there and back to the route: an estimate until detourRefined.
@property(nonatomic, readonly) double detourS;
@property(nonatomic, readonly) BOOL detourRefined;
// The core's ranking: detour plus a little for each second ahead. Lower is better.
@property(nonatomic, readonly) double score;
// Motorway services on the other carriageway, reachable only by turning around.
@property(nonatomic, readonly) BOOL farCarriageway;
// The best trade-off between detour and distance ahead.
@property(nonatomic, readonly) BOOL best;
@property(nonatomic, readonly) NSString * openingHours;
@property(nonatomic, readonly) MWMAlongRouteOpenState openState;
// OSM charge sockets, not shown yet (EV filters are phase 4).
@property(nonatomic, readonly) NSString * chargeSockets;

// The distance from the user along the route. |userDistAlongM| is negative if unknown.
- (double)distanceAheadForUserDistance:(double)userDistAlongM;
// YES if |other| is the same feature.
- (BOOL)isSamePlaceAs:(MWMAlongRouteResult *)other;

@end

@interface MWMAlongRouteUpdate : NSObject

@property(nonatomic, readonly) uint64_t requestId;
@property(nonatomic, readonly) MWMAlongRouteStatus status;
// YES if the routed detours come in another update.
@property(nonatomic, readonly) BOOL refining;
// Ordered by distance ahead, far-carriageway results last.
@property(nonatomic, readonly) NSArray<MWMAlongRouteResult *> * results;

@end

typedef void (^MWMAlongRouteUpdateBlock)(MWMAlongRouteUpdate * update);

@interface MWMAlongRouteSearch : NSObject

// Starts a search along the followed car route and cancels the previous one. |onUpdate| gets estimated detours
// first, then routed ones. Returns the request id, or 0 if there is no car route (then |onUpdate| is never called).
+ (uint64_t)searchCategory:(MWMAlongRouteCategory)category onUpdate:(MWMAlongRouteUpdateBlock)onUpdate;
// Cancels the request in progress. Its block isn't called any more.
+ (void)cancel;
// The user's distance along the followed route now, or a negative value.
+ (double)distanceAlongRoute;
// YES while following a car route: the in-drive search buttons search along the route.
+ (BOOL)isAvailable;

// Adds |result| as a stop without leaving navigation. Returns NO if the route can't be changed while following: then
// the caller adds it as in route planning.
+ (BOOL)addStop:(MWMAlongRouteResult *)result;
// Adds |result| as in route planning and rebuilds the route.
+ (void)addStopAndRebuild:(MWMAlongRouteResult *)result;
// The intermediate index of the stop at |result|, or -1.
+ (NSInteger)stopIndexForResult:(MWMAlongRouteResult *)result;
// Removes the intermediate stop |index| without leaving navigation.
+ (BOOL)removeStopAtIndex:(NSInteger)index;
// Opens the place page of |result|.
+ (void)showPlace:(MWMAlongRouteResult *)result;

+ (NSString *)formattedDistance:(double)meters;

@end

NS_ASSUME_NONNULL_END
