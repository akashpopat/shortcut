typedef NS_ENUM(NSUInteger, MWMNavigationDashboardState) {
  MWMNavigationDashboardStateHidden,
  MWMNavigationDashboardStatePrepare,
  MWMNavigationDashboardStatePlanning,
  MWMNavigationDashboardStateError,
  MWMNavigationDashboardStateReady,
  MWMNavigationDashboardStateNavigation
};

@interface MWMNavigationDashboardManager : NSObject

+ (nonnull MWMNavigationDashboardManager *)sharedManager;

@property(nonatomic, readonly) MWMNavigationDashboardState state;

- (instancetype _Nonnull)init __attribute__((unavailable("init is not available")));
- (instancetype _Nonnull)initWithParentView:(UIView *_Nonnull)view;
- (void)setRouteBuilderProgress:(CGFloat)progress;

- (void)onRoutePrepare;
- (void)onRoutePlanning;
- (void)onRouteError:(NSString *_Nonnull)error;
- (void)onRouteReady:(BOOL)hasWarnings;
- (void)onRouteStart;
- (void)onRouteStop;
- (void)onRoutePointsUpdated;

+ (void)updateNavigationInfoAvailableArea:(CGRect)frame;

/// Shortcut (#362): shows the banner of a faster route offered while navigating, with Switch and Keep buttons and a
/// bar counting down |timeout|. The core times the offer out and reports it: then call hideFasterRouteOffer:.
/// Returns NO if there is no navigation screen to show it on.
- (BOOL)showFasterRouteOffer:(uint64_t)offerId
                       title:(NSString * _Nonnull)title
                     details:(NSString * _Nonnull)details
                     timeout:(NSTimeInterval)timeout
                    onSwitch:(void (^_Nonnull)(uint64_t offerId))onSwitch
                      onKeep:(void (^_Nonnull)(uint64_t offerId))onKeep;
/// Hides the banner of the offer |offerId|, or of any offer if it is 0.
- (void)hideFasterRouteOffer:(uint64_t)offerId;

@end
