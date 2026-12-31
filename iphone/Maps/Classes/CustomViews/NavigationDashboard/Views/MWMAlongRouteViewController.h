#import <UIKit/UIKit.h>

NS_ASSUME_NONNULL_BEGIN

// A button of the in-drive search while navigating by car: one category, or two shown as tabs (#359).
typedef NS_ENUM(NSInteger, MWMAlongRouteGroup) {
  MWMAlongRouteGroupFuel,  // Fuel and charging.
  MWMAlongRouteGroupRest,  // Rest areas and toilets.
  MWMAlongRouteGroupFood,
  MWMAlongRouteGroupParking
};

// Results of a search along the route: at most 6 large rows, ordered by distance ahead, the best one marked, services
// on the other carriageway greyed at the bottom. Tapping a row adds it as a stop and navigation goes on; a long press
// opens the place page. No text input.
@interface MWMAlongRouteViewController : UIViewController

+ (void)presentForGroup:(MWMAlongRouteGroup)group;

@end

NS_ASSUME_NONNULL_END
