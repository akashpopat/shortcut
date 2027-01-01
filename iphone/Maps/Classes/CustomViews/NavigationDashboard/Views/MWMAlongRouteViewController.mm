#import "MWMAlongRouteViewController.h"
#import "MWMAlongRouteSearch.h"
#import "MWMFrameworkListener.h"
#import "MWMFrameworkObservers.h"
#import "MWMLocationManager.h"
#import "MWMLocationObserver.h"
#import "MWMRouter.h"
#import "MWMTextToSpeech.h"
#import "MapViewController.h"
#import "SwiftBridge.h"

namespace
{
// At most this many rows, so that the list is read at a glance while driving.
NSUInteger constexpr kMaxRows = 6;
// Results this far behind the user are passed: a little tolerance for the projection onto the route.
double constexpr kPassedToleranceM = 50;
// Closes itself without input or new results, so it doesn't stay over the map while driving.
NSTimeInterval constexpr kAutoCloseTimeout = 20;
// Long enough to read it and reach Undo while driving.
NSTimeInterval constexpr kUndoTimeout = 7;
// When all the results are on the other carriageway, at most this many of them.
NSUInteger constexpr kMaxFarOnlyRows = 3;
// The stop mark appears when the new route is ready. Undo waits for it this long.
NSTimeInterval constexpr kUndoRetryInterval = 0.5;
NSInteger constexpr kUndoMaxRetries = 30;
CGFloat constexpr kRowHeight = 72;
CGFloat constexpr kControlHeight = 44;
// At least the header and two rows: in compact height the header is just the tabs.
CGFloat constexpr kMinSheetHeight = 250;
NSString * const kTabKeyPrefix = @"AlongRouteTab.";
NSString * const kSeparator = @" · ";

NSString * TypeString(NSString * key)
{
  return NSLocalizedStringFromTable(key, @"LocalizableTypes", nil);
}

NSArray<NSNumber *> * CategoriesOf(MWMAlongRouteGroup group)
{
  switch (group)
  {
  case MWMAlongRouteGroupFuel: return @[@(MWMAlongRouteCategoryFuel), @(MWMAlongRouteCategoryEvCharging)];
  case MWMAlongRouteGroupRest: return @[@(MWMAlongRouteCategoryRestArea), @(MWMAlongRouteCategoryToilets)];
  case MWMAlongRouteGroupFood: return @[@(MWMAlongRouteCategoryFood)];
  case MWMAlongRouteGroupParking: return @[@(MWMAlongRouteCategoryParking)];
  }
}

NSArray<NSString *> * LabelsOf(MWMAlongRouteGroup group)
{
  switch (group)
  {
  case MWMAlongRouteGroupFuel: return @[L(@"category_fuel"), TypeString(@"type.amenity.charging_station")];
  case MWMAlongRouteGroupRest: return @[TypeString(@"type.highway.rest_area"), L(@"category_toilet")];
  case MWMAlongRouteGroupFood: return @[L(@"category_eat")];
  case MWMAlongRouteGroupParking: return @[L(@"category_parking")];
  }
}

BOOL IsPassed(MWMAlongRouteResult * r, double userDistAlongM)
{
  return [r distanceAheadForUserDistance:userDistAlongM] < -kPassedToleranceM;
}

// At most kMaxRows results by the core's score (detour against distance ahead), so that a quick stop further on beats a
// long detour right ahead. If there are far-carriageway results, the best of them takes the last row; if all are on the
// far carriageway, at most kMaxFarOnlyRows. Ordered by distance ahead, far-carriageway results last. The same as
// AlongRouteRows.select() on Android.
NSArray<MWMAlongRouteResult *> * SelectRows(NSArray<MWMAlongRouteResult *> * results, double userDistAlongM)
{
  NSMutableArray<MWMAlongRouteResult *> * near = [NSMutableArray array];
  NSMutableArray<MWMAlongRouteResult *> * far = [NSMutableArray array];
  for (MWMAlongRouteResult * r in results)
  {
    if (IsPassed(r, userDistAlongM))
      continue;
    [(r.farCarriageway ? far : near) addObject:r];
  }
  auto const comparatorFor = ^NSComparator(double (^key)(MWMAlongRouteResult *)) {
    return ^NSComparisonResult(MWMAlongRouteResult * a, MWMAlongRouteResult * b) {
      double const ka = key(a);
      double const kb = key(b);
      if (ka == kb)
        return NSOrderedSame;
      return ka < kb ? NSOrderedAscending : NSOrderedDescending;
    };
  };
  NSComparator const byScore = comparatorFor(^double(MWMAlongRouteResult * r) { return r.score; });
  NSComparator const byDistance = comparatorFor(^double(MWMAlongRouteResult * r) { return r.distAlongM; });
  // Stable sorts: the core's order stays among equal results.
  [near sortWithOptions:NSSortStable usingComparator:byScore];
  [far sortWithOptions:NSSortStable usingComparator:byScore];
  NSUInteger const nearCount = MIN(near.count, kMaxRows - MIN(far.count, 1));
  NSUInteger const farCount = MIN(far.count, nearCount == 0 ? kMaxFarOnlyRows : kMaxRows - nearCount);

  NSMutableArray<MWMAlongRouteResult *> * shown = [[near subarrayWithRange:NSMakeRange(0, nearCount)] mutableCopy];
  [shown sortWithOptions:NSSortStable usingComparator:byDistance];
  NSMutableArray<MWMAlongRouteResult *> * shownFar = [[far subarrayWithRange:NSMakeRange(0, farCount)] mutableCopy];
  [shownFar sortWithOptions:NSSortStable usingComparator:byDistance];
  [shown addObjectsFromArray:shownFar];
  return shown;
}

// The routed detours of the same request replace the estimates in the same rows: the rows don't move. Places the
// routing dropped go away; new places wait for the next search. As AlongRouteRows.refine() on Android.
NSArray<MWMAlongRouteResult *> * RefineRows(NSArray<MWMAlongRouteResult *> * shown,
                                            NSArray<MWMAlongRouteResult *> * refined)
{
  NSMutableArray<MWMAlongRouteResult *> * rows = [NSMutableArray array];
  for (MWMAlongRouteResult * old in shown)
  {
    for (MWMAlongRouteResult * r in refined)
    {
      if ([r isSamePlaceAs:old])
      {
        [rows addObject:r];
        break;
      }
    }
  }
  return rows;
}

// The place to badge: the lowest score that is reachable directly and not closed at arrival.
MWMAlongRouteResult * PickBest(NSArray<MWMAlongRouteResult *> * shown, double userDistAlongM)
{
  MWMAlongRouteResult * best = nil;
  for (MWMAlongRouteResult * r in shown)
  {
    if (r.farCarriageway || r.openState == MWMAlongRouteOpenStateClosed || IsPassed(r, userDistAlongM))
      continue;
    if (!best || r.score < best.score)
      best = r;
  }
  return best;
}

int DetourMinutes(MWMAlongRouteResult * r)
{
  return static_cast<int>(MAX(1, lround(r.detourS / 60.0)));
}

NSString * OpenStateText(MWMAlongRouteOpenState state)
{
  switch (state)
  {
  case MWMAlongRouteOpenStateOpen: return L(@"editor_time_open");
  case MWMAlongRouteOpenStateClosed: return L(@"closed");
  case MWMAlongRouteOpenStateTwentyFourSeven: return L(@"twentyfour_seven");
  case MWMAlongRouteOpenStateUnknown: return nil;
  }
}

// "42 km · +3 min · Open", "~+3 min" while the detour is an estimate.
NSString * DetailsText(MWMAlongRouteResult * r, double userDistAlongM)
{
  NSMutableArray<NSString *> * parts = [NSMutableArray array];
  [parts addObject:[MWMAlongRouteSearch formattedDistance:MAX(0, [r distanceAheadForUserDistance:userDistAlongM])]];
  int const minutes = DetourMinutes(r);
  [parts
      addObject:[NSString stringWithFormat:L(r.detourRefined ? @"along_route_detour" : @"along_route_detour_estimate"),
                                           minutes]];
  if (NSString * open = OpenStateText(r.openState))
    [parts addObject:open];
  if (r.farCarriageway)
    [parts addObject:L(@"along_route_other_carriageway")];
  return [parts componentsJoinedByString:kSeparator];
}

NSString * TitleText(MWMAlongRouteResult * r)
{
  return r.title.length > 0 ? r.title : r.typeName;
}
}  // namespace

#pragma mark - Undo bar

// "Adding stop: Aral, in 42 km · Undo" over the map, and the same line spoken by the voice instructions. "Adding": the
// route is still being rebuilt, and a failure toast may follow.
@interface MWMAlongRouteUndoBar : UIView
@property(nonatomic) MWMAlongRouteResult * result;
@property(nonatomic) NSInteger retries;
@end

@implementation MWMAlongRouteUndoBar

static MWMAlongRouteUndoBar * gUndoBar;

+ (void)showForResult:(MWMAlongRouteResult *)result title:(NSString *)title distance:(NSString *)distance
{
  [gUndoBar removeFromSuperview];
  UIWindow * window = [MapViewController sharedController].view.window;
  if (!window)
    return;

  MWMAlongRouteUndoBar * bar = [[MWMAlongRouteUndoBar alloc] init];
  bar.result = result;
  bar.translatesAutoresizingMaskIntoConstraints = NO;
  bar.backgroundColor = UIColor.secondarySystemBackgroundColor;
  bar.layer.cornerRadius = 12;
  bar.layer.shadowOpacity = 0.25;
  bar.layer.shadowRadius = 6;
  bar.layer.shadowOffset = CGSizeMake(0, 2);

  UILabel * label = [[UILabel alloc] init];
  label.translatesAutoresizingMaskIntoConstraints = NO;
  label.text = [NSString stringWithFormat:L(@"along_route_adding_stop"), title, distance];
  label.font = [UIFont preferredFontForTextStyle:UIFontTextStyleBody];
  label.textColor = UIColor.labelColor;
  label.numberOfLines = 2;

  UIButton * undo = [UIButton buttonWithType:UIButtonTypeSystem];
  undo.translatesAutoresizingMaskIntoConstraints = NO;
  [undo setTitle:L(@"along_route_undo") forState:UIControlStateNormal];
  undo.titleLabel.font = [UIFont preferredFontForTextStyle:UIFontTextStyleHeadline];
  [undo addTarget:bar action:@selector(undo) forControlEvents:UIControlEventTouchUpInside];
  [undo setContentCompressionResistancePriority:UILayoutPriorityRequired forAxis:UILayoutConstraintAxisHorizontal];

  [bar addSubview:label];
  [bar addSubview:undo];
  [window addSubview:bar];
  UILayoutGuide * safe = window.safeAreaLayoutGuide;
  [NSLayoutConstraint activateConstraints:@[
    [bar.leadingAnchor constraintEqualToAnchor:safe.leadingAnchor constant:16],
    [bar.trailingAnchor constraintEqualToAnchor:safe.trailingAnchor constant:-16],
    [bar.bottomAnchor constraintEqualToAnchor:safe.bottomAnchor constant:-80],
    [bar.heightAnchor constraintGreaterThanOrEqualToConstant:56],
    [label.leadingAnchor constraintEqualToAnchor:bar.leadingAnchor constant:16],
    [label.topAnchor constraintEqualToAnchor:bar.topAnchor constant:8],
    [label.bottomAnchor constraintEqualToAnchor:bar.bottomAnchor constant:-8],
    [undo.leadingAnchor constraintEqualToAnchor:label.trailingAnchor constant:8],
    [undo.trailingAnchor constraintEqualToAnchor:bar.trailingAnchor constant:-12],
    [undo.centerYAnchor constraintEqualToAnchor:bar.centerYAnchor],
    [undo.heightAnchor constraintGreaterThanOrEqualToConstant:kControlHeight],
    [undo.widthAnchor constraintGreaterThanOrEqualToConstant:kControlHeight],
  ]];
  gUndoBar = bar;
  UIAccessibilityPostNotification(UIAccessibilityAnnouncementNotification, label.text);
  [bar performSelector:@selector(hide) withObject:nil afterDelay:kUndoTimeout];
  [self speak:title distance:distance];
}

// Says nothing when the line isn't in the language of the voice yet, rather than English with a foreign voice.
+ (void)speak:(NSString *)title distance:(NSString *)distance
{
  if (![MWMRouter areTurnNotificationsEnabled])
    return;
  NSString * voiceLanguage = [MWMTextToSpeech tts].voice.language;
  if (voiceLanguage.length == 0)
    return;
  NSString * language = [voiceLanguage componentsSeparatedByString:@"-"].firstObject;
  NSString * key = @"along_route_adding_stop";
  NSString * path = [NSBundle.mainBundle pathForResource:@"Localizable"
                                                  ofType:@"strings"
                                             inDirectory:nil
                                         forLocalization:language];
  NSString * format = path
                        ? [[NSBundle bundleWithPath:path.stringByDeletingLastPathComponent] localizedStringForKey:key
                                                                                                            value:nil
                                                                                                            table:nil]
                        : nil;
  NSString * englishPath = [NSBundle.mainBundle pathForResource:@"Localizable"
                                                         ofType:@"strings"
                                                    inDirectory:nil
                                                forLocalization:@"en"];
  NSString * english =
      englishPath ? [[NSBundle bundleWithPath:englishPath.stringByDeletingLastPathComponent] localizedStringForKey:key
                                                                                                             value:nil
                                                                                                             table:nil]
                  : nil;
  if (format.length == 0 || [format isEqualToString:key] ||
      (![language isEqualToString:@"en"] && [format isEqualToString:english]))
    return;
  [[MWMTextToSpeech tts] play:[NSString stringWithFormat:format, title, distance]];
}

- (void)hide
{
  [NSObject cancelPreviousPerformRequestsWithTarget:self];
  [self removeFromSuperview];
  if (gUndoBar == self)
    gUndoBar = nil;
}

- (void)undo
{
  // hide drops the last strong reference held by gUndoBar.
  MWMAlongRouteUndoBar * bar = self;
  [bar hide];
  bar.retries = 0;
  [bar removeStop];
}

- (void)removeStop
{
  if (![MWMRouter isOnRoute])
    return;
  NSInteger const index = [MWMAlongRouteSearch stopIndexForResult:self.result];
  if (index >= 0)
  {
    [MWMAlongRouteSearch removeStopAtIndex:index];
    return;
  }
  if (self.retries++ < kUndoMaxRetries)
    [self performSelector:@selector(removeStop) withObject:nil afterDelay:kUndoRetryInterval];
}

@end

#pragma mark - Row

@interface MWMAlongRouteCell : UITableViewCell
@property(nonatomic) UILabel * titleLabel;
@property(nonatomic) UILabel * bestLabel;
@property(nonatomic) UILabel * detailsLabel;
@end

@implementation MWMAlongRouteCell

- (instancetype)initWithStyle:(UITableViewCellStyle)style reuseIdentifier:(NSString *)reuseIdentifier
{
  self = [super initWithStyle:style reuseIdentifier:reuseIdentifier];
  if (!self)
    return nil;
  self.backgroundColor = UIColor.clearColor;

  _titleLabel = [[UILabel alloc] init];
  _titleLabel.font = [UIFont preferredFontForTextStyle:UIFontTextStyleTitle3];
  _titleLabel.textColor = UIColor.labelColor;
  [_titleLabel setContentCompressionResistancePriority:UILayoutPriorityDefaultLow
                                               forAxis:UILayoutConstraintAxisHorizontal];

  _bestLabel = [[UILabel alloc] init];
  _bestLabel.text = [NSString stringWithFormat:@" %@ ", L(@"along_route_best")];
  _bestLabel.font = [UIFont boldSystemFontOfSize:14];
  _bestLabel.textColor = UIColor.whiteColor;
  _bestLabel.backgroundColor = UIColor.systemGreenColor;
  _bestLabel.layer.cornerRadius = 4;
  _bestLabel.layer.masksToBounds = YES;
  [_bestLabel setContentCompressionResistancePriority:UILayoutPriorityRequired
                                              forAxis:UILayoutConstraintAxisHorizontal];
  [_bestLabel setContentHuggingPriority:UILayoutPriorityRequired forAxis:UILayoutConstraintAxisHorizontal];

  _detailsLabel = [[UILabel alloc] init];
  _detailsLabel.font = [UIFont preferredFontForTextStyle:UIFontTextStyleBody];
  _detailsLabel.textColor = UIColor.secondaryLabelColor;
  _detailsLabel.numberOfLines = 2;

  UIStackView * titleRow = [[UIStackView alloc] initWithArrangedSubviews:@[_titleLabel, _bestLabel]];
  titleRow.spacing = 8;
  titleRow.alignment = UIStackViewAlignmentCenter;
  UIStackView * texts = [[UIStackView alloc] initWithArrangedSubviews:@[titleRow, _detailsLabel]];
  texts.axis = UILayoutConstraintAxisVertical;
  texts.spacing = 2;
  texts.translatesAutoresizingMaskIntoConstraints = NO;
  [self.contentView addSubview:texts];

  UIImageView * add = [[UIImageView alloc] initWithImage:[UIImage systemImageNamed:@"plus.circle"]];
  add.translatesAutoresizingMaskIntoConstraints = NO;
  add.preferredSymbolConfiguration = [UIImageSymbolConfiguration configurationWithPointSize:26];
  add.tintColor = UIColor.linkColor;
  [self.contentView addSubview:add];

  [NSLayoutConstraint activateConstraints:@[
    [texts.leadingAnchor constraintEqualToAnchor:self.contentView.layoutMarginsGuide.leadingAnchor],
    [texts.topAnchor constraintGreaterThanOrEqualToAnchor:self.contentView.topAnchor constant:8],
    [texts.bottomAnchor constraintLessThanOrEqualToAnchor:self.contentView.bottomAnchor constant:-8],
    [texts.centerYAnchor constraintEqualToAnchor:self.contentView.centerYAnchor],
    [add.leadingAnchor constraintEqualToAnchor:texts.trailingAnchor constant:8],
    [add.trailingAnchor constraintEqualToAnchor:self.contentView.layoutMarginsGuide.trailingAnchor],
    [add.centerYAnchor constraintEqualToAnchor:self.contentView.centerYAnchor],
    [add.widthAnchor constraintEqualToConstant:kControlHeight],
    [add.heightAnchor constraintEqualToConstant:kControlHeight],
  ]];
  add.contentMode = UIViewContentModeCenter;
  return self;
}

@end

#pragma mark - Results

@interface MWMAlongRouteViewController () <UITableViewDataSource,
                                           UITableViewDelegate,
                                           MWMLocationObserver,
                                           MWMFrameworkRouteBuilderObserver>

@property(nonatomic) MWMAlongRouteGroup group;
@property(nonatomic) NSInteger tab;
@property(nonatomic) uint64_t requestId;
// The places shown, in their rows, for request shownRequestId. Location updates change only the text of the cells.
@property(nonatomic) NSArray<MWMAlongRouteResult *> * rows;
@property(nonatomic) uint64_t shownRequestId;
@property(nonatomic) double userDistAlongM;

@property(nonatomic) UILabel * titleLabel;
// The title row, hidden in compact height (landscape) to leave room for the rows.
@property(nonatomic) UIView * header;
// The far-side confirmation is shown: the sheet doesn't close itself meanwhile.
@property(nonatomic) BOOL confirming;
@property(nonatomic) UIActivityIndicatorView * spinner;
@property(nonatomic) UISegmentedControl * tabs;
@property(nonatomic) UIView * messageView;
@property(nonatomic) UILabel * messageLabel;
@property(nonatomic) UIButton * retryButton;
@property(nonatomic) UITableView * tableView;

@end

@implementation MWMAlongRouteViewController

+ (void)presentForGroup:(MWMAlongRouteGroup)group
{
  MapViewController * mapViewController = [MapViewController sharedController];
  if (mapViewController.presentedViewController)
    return;
  MWMAlongRouteViewController * vc = [[MWMAlongRouteViewController alloc] initWithGroup:group];
  UISheetPresentationController * sheet = vc.sheetPresentationController;
  // About half the screen, edge-attached also in compact height (not full height): the map and the car arrow stay
  // visible above it, and the rows scroll inside. On a short screen (landscape, car mounts) more, so that at least two
  // rows show; the medium detent alone would leave less than one there.
  if (@available(iOS 16.0, *))
  {
    UISheetPresentationControllerDetent * detent = [UISheetPresentationControllerDetent
        customDetentWithIdentifier:@"alongRoute"
                          resolver:^CGFloat(id<UISheetPresentationControllerDetentResolutionContext> context) {
                            CGFloat const maxHeight = context.maximumDetentValue;
                            return MIN(maxHeight, MAX(maxHeight / 2, kMinSheetHeight));
                          }];
    sheet.detents = @[detent];
    // The map stays visible and keeps following above the sheet.
    sheet.largestUndimmedDetentIdentifier = detent.identifier;
  }
  else
  {
    sheet.detents = @[UISheetPresentationControllerDetent.mediumDetent];
    sheet.largestUndimmedDetentIdentifier = UISheetPresentationControllerDetentIdentifierMedium;
  }
  sheet.prefersGrabberVisible = YES;
  sheet.prefersEdgeAttachedInCompactHeight = YES;
  [mapViewController presentViewController:vc animated:YES completion:nil];
}

- (instancetype)initWithGroup:(MWMAlongRouteGroup)group
{
  self = [super initWithNibName:nil bundle:nil];
  if (self)
  {
    _group = group;
    NSInteger const tab = [NSUserDefaults.standardUserDefaults integerForKey:[self tabKey]];
    _tab = MAX(0, MIN(tab, static_cast<NSInteger>(CategoriesOf(group).count) - 1));
    _rows = @[];
    _userDistAlongM = -1;
  }
  return self;
}

- (NSString *)tabKey
{
  return [kTabKeyPrefix stringByAppendingFormat:@"%ld", static_cast<long>(self.group)];
}

- (void)viewDidLoad
{
  [super viewDidLoad];
  self.view.backgroundColor = UIColor.systemBackgroundColor;

  self.titleLabel = [[UILabel alloc] init];
  self.titleLabel.font = [UIFont preferredFontForTextStyle:UIFontTextStyleTitle2];
  self.titleLabel.textColor = UIColor.labelColor;
  self.titleLabel.adjustsFontForContentSizeCategory = YES;

  self.spinner = [[UIActivityIndicatorView alloc] initWithActivityIndicatorStyle:UIActivityIndicatorViewStyleMedium];
  self.spinner.hidesWhenStopped = YES;

  UIButton * close = [UIButton buttonWithType:UIButtonTypeClose];
  close.accessibilityLabel = L(@"close");
  [close addTarget:self action:@selector(close) forControlEvents:UIControlEventTouchUpInside];
  [NSLayoutConstraint activateConstraints:@[
    [close.widthAnchor constraintEqualToConstant:kControlHeight],
    [close.heightAnchor constraintEqualToConstant:kControlHeight],
  ]];

  UIStackView * header = [[UIStackView alloc] initWithArrangedSubviews:@[self.titleLabel, self.spinner, close]];
  self.header = header;
  header.spacing = 8;
  header.alignment = UIStackViewAlignmentCenter;
  [self.titleLabel setContentHuggingPriority:UILayoutPriorityDefaultLow forAxis:UILayoutConstraintAxisHorizontal];

  NSArray<NSString *> * labels = LabelsOf(self.group);
  self.tabs = [[UISegmentedControl alloc] initWithItems:labels];
  self.tabs.selectedSegmentIndex = self.tab;
  self.tabs.hidden = labels.count < 2;
  [self.tabs setTitleTextAttributes:@{NSFontAttributeName: [UIFont preferredFontForTextStyle:UIFontTextStyleHeadline]}
                           forState:UIControlStateNormal];
  [self.tabs addTarget:self action:@selector(tabChanged) forControlEvents:UIControlEventValueChanged];
  [self.tabs.heightAnchor constraintEqualToConstant:kControlHeight].active = YES;

  self.messageLabel = [[UILabel alloc] init];
  self.messageLabel.font = [UIFont preferredFontForTextStyle:UIFontTextStyleBody];
  self.messageLabel.textColor = UIColor.secondaryLabelColor;
  self.messageLabel.numberOfLines = 0;
  self.retryButton = [UIButton buttonWithType:UIButtonTypeSystem];
  [self.retryButton setTitle:L(@"downloader_retry") forState:UIControlStateNormal];
  self.retryButton.titleLabel.font = [UIFont preferredFontForTextStyle:UIFontTextStyleHeadline];
  [self.retryButton addTarget:self action:@selector(retry) forControlEvents:UIControlEventTouchUpInside];
  [self.retryButton.heightAnchor constraintGreaterThanOrEqualToConstant:kControlHeight].active = YES;
  [self.retryButton setContentHuggingPriority:UILayoutPriorityRequired forAxis:UILayoutConstraintAxisHorizontal];
  UIStackView * message = [[UIStackView alloc] initWithArrangedSubviews:@[self.messageLabel, self.retryButton]];
  message.spacing = 8;
  message.alignment = UIStackViewAlignmentCenter;
  message.hidden = YES;
  self.messageView = message;

  UIStackView * top = [[UIStackView alloc] initWithArrangedSubviews:@[header, self.tabs, message]];
  top.axis = UILayoutConstraintAxisVertical;
  top.spacing = 8;
  top.translatesAutoresizingMaskIntoConstraints = NO;
  [self.view addSubview:top];

  self.tableView = [[UITableView alloc] initWithFrame:CGRectZero style:UITableViewStylePlain];
  self.tableView.translatesAutoresizingMaskIntoConstraints = NO;
  self.tableView.dataSource = self;
  self.tableView.delegate = self;
  self.tableView.rowHeight = UITableViewAutomaticDimension;
  self.tableView.estimatedRowHeight = kRowHeight;
  self.tableView.backgroundColor = UIColor.clearColor;
  self.tableView.tableFooterView = [[UIView alloc] init];
  [self.tableView registerClass:MWMAlongRouteCell.class forCellReuseIdentifier:@"row"];
  UILongPressGestureRecognizer * longPress =
      [[UILongPressGestureRecognizer alloc] initWithTarget:self action:@selector(longPress:)];
  [self.tableView addGestureRecognizer:longPress];
  [self.view addSubview:self.tableView];

  UILayoutGuide * margins = self.view.layoutMarginsGuide;
  [NSLayoutConstraint activateConstraints:@[
    [top.leadingAnchor constraintEqualToAnchor:margins.leadingAnchor],
    [top.trailingAnchor constraintEqualToAnchor:margins.trailingAnchor],
    [top.topAnchor constraintEqualToAnchor:self.view.topAnchor constant:20],
    [self.tableView.leadingAnchor constraintEqualToAnchor:self.view.leadingAnchor],
    [self.tableView.trailingAnchor constraintEqualToAnchor:self.view.trailingAnchor],
    [self.tableView.topAnchor constraintEqualToAnchor:top.bottomAnchor constant:4],
    [self.tableView.bottomAnchor constraintEqualToAnchor:self.view.bottomAnchor],
  ]];
}

- (void)viewWillAppear:(BOOL)animated
{
  [super viewWillAppear:animated];
  [MWMLocationManager addObserver:self];
  [MWMFrameworkListener addObserver:self];
  // Not shown again after a while in the background: the results would be stale.
  [NSNotificationCenter.defaultCenter addObserver:self
                                         selector:@selector(close)
                                             name:UIApplicationDidEnterBackgroundNotification
                                           object:nil];
  [self search];
  [self restartAutoClose];
}

- (void)viewWillDisappear:(BOOL)animated
{
  [super viewWillDisappear:animated];
  [NSObject cancelPreviousPerformRequestsWithTarget:self selector:@selector(close) object:nil];
  [MWMLocationManager removeObserver:self];
  [MWMFrameworkListener removeObserver:self];
  [NSNotificationCenter.defaultCenter removeObserver:self name:UIApplicationDidEnterBackgroundNotification object:nil];
  if (self.requestId != 0)
    [MWMAlongRouteSearch cancel];
  self.requestId = 0;
}

- (void)restartAutoClose
{
  [NSObject cancelPreviousPerformRequestsWithTarget:self selector:@selector(close) object:nil];
  if (!self.confirming)
    [self performSelector:@selector(close) withObject:nil afterDelay:kAutoCloseTimeout];
}

- (void)viewWillLayoutSubviews
{
  [super viewWillLayoutSubviews];
  self.header.hidden = self.traitCollection.verticalSizeClass == UIUserInterfaceSizeClassCompact;
}

- (void)close
{
  // From the presenter: also dismisses a confirmation shown over the sheet.
  UIViewController * presenter = self.presentingViewController;
  [presenter ?: self dismissViewControllerAnimated:YES completion:nil];
}

- (void)retry
{
  [self restartAutoClose];
  [self search];
}

- (void)tabChanged
{
  self.tab = self.tabs.selectedSegmentIndex;
  [NSUserDefaults.standardUserDefaults setInteger:self.tab forKey:[self tabKey]];
  [self restartAutoClose];
  [self search];
}

- (void)search
{
  self.titleLabel.text = LabelsOf(self.group)[self.tab];
  self.rows = @[];
  self.shownRequestId = 0;
  [self.tableView reloadData];
  auto const category = static_cast<MWMAlongRouteCategory>(CategoriesOf(self.group)[self.tab].integerValue);
  __weak __typeof(self) weakSelf = self;
  self.requestId = [MWMAlongRouteSearch searchCategory:category
                                              onUpdate:^(MWMAlongRouteUpdate * update) { [weakSelf onUpdate:update]; }];
  if (self.requestId == 0)
  {
    [self.spinner stopAnimating];
    [self showMessage:L(@"along_route_no_route") canRetry:NO];
    return;
  }
  [self.spinner startAnimating];
  self.messageView.hidden = YES;
}

- (void)onUpdate:(MWMAlongRouteUpdate *)update
{
  if (update.requestId != self.requestId)
    return;
  if (update.status == MWMAlongRouteStatusRouteChanged)
  {
    [self search];
    return;
  }
  // Estimated detours first, then the routed ones in the same rows.
  BOOL const sameRequest = update.requestId == self.shownRequestId;
  NSUInteger const oldCount = self.rows.count;
  self.userDistAlongM = [MWMAlongRouteSearch distanceAlongRoute];
  self.rows = sameRequest ? RefineRows(self.rows, update.results) : SelectRows(update.results, self.userDistAlongM);
  self.shownRequestId = update.requestId;
  if (update.refining)
    [self.spinner startAnimating];
  else
    [self.spinner stopAnimating];
  // The routed detours of the same rows: the cells are updated in place, so that a tap at this moment isn't lost.
  if (sameRequest && self.rows.count == oldCount)
    [self updateVisibleCells];
  else
    [self.tableView reloadData];
  // New rows to read: the time without input starts again.
  [self restartAutoClose];
  if (update.refining)
    return;
  // Cancelled from outside, e.g. by another search: the rows so far stay, or a retry.
  if (update.status == MWMAlongRouteStatusCancelled)
  {
    if (self.rows.count == 0)
      [self showMessage:L(@"along_route_cancelled") canRetry:YES];
  }
  else if (update.status == MWMAlongRouteStatusTimedOut)
    [self showMessage:L(@"along_route_timed_out") canRetry:YES];
  else if (self.rows.count == 0)
    [self showMessage:L(@"along_route_empty") canRetry:YES];
}

- (void)showMessage:(NSString *)message canRetry:(BOOL)canRetry
{
  self.messageView.hidden = NO;
  self.messageLabel.text = message;
  self.retryButton.hidden = !canRetry;
}

// The same places in the same rows: reconfigures the visible cells in place, so that a tap or a long press in progress
// is not lost when a location update comes.
- (void)updateVisibleCells
{
  self.userDistAlongM = [MWMAlongRouteSearch distanceAlongRoute];
  for (NSIndexPath * indexPath in self.tableView.indexPathsForVisibleRows)
  {
    auto cell = static_cast<MWMAlongRouteCell *>([self.tableView cellForRowAtIndexPath:indexPath]);
    if (cell)
      [self configureCell:cell atIndexPath:indexPath];
  }
}

- (MWMAlongRouteResult *)resultAtIndexPath:(NSIndexPath *)indexPath
{
  return indexPath.row < static_cast<NSInteger>(self.rows.count) ? self.rows[indexPath.row] : nil;
}

#pragma mark - Actions

- (void)confirmFarSide:(MWMAlongRouteResult *)result
{
  // Reaching it means turning around at the next junction. No auto-close while it asks.
  self.confirming = YES;
  [self restartAutoClose];
  UIAlertController * alert = [UIAlertController
      alertControllerWithTitle:nil
                       message:[NSString stringWithFormat:L(@"along_route_far_side_confirm"), DetourMinutes(result)]
                preferredStyle:UIAlertControllerStyleAlert];
  __weak __typeof(self) weakSelf = self;
  [alert addAction:[UIAlertAction actionWithTitle:L(@"cancel")
                                            style:UIAlertActionStyleCancel
                                          handler:^(UIAlertAction *) {
                                            __typeof(self) strongSelf = weakSelf;
                                            strongSelf.confirming = NO;
                                            [strongSelf restartAutoClose];
                                          }]];
  [alert addAction:[UIAlertAction actionWithTitle:L(@"placepage_add_stop")
                                            style:UIAlertActionStyleDefault
                                          handler:^(UIAlertAction *) {
                                            __typeof(self) strongSelf = weakSelf;
                                            strongSelf.confirming = NO;
                                            [strongSelf addStop:result];
                                          }]];
  [self presentViewController:alert animated:YES completion:nil];
}

- (void)addStop:(MWMAlongRouteResult *)result
{
  NSString * title = TitleText(result);
  // Adding a place the route already goes to changes nothing: there is nothing to undo.
  BOOL const alreadyStop = [MWMAlongRouteSearch stopIndexForResult:result] >= 0;
  NSUInteger const failures = [MWMRouter stopEditFailureCount];
  if (![MWMAlongRouteSearch addStop:result])
  {
    // Not following the route: add the stop as in route planning.
    [self dismissViewControllerAnimated:YES completion:nil];
    [MWMAlongRouteSearch addStopAndRebuild:result];
    return;
  }
  // Another stop edit is still building: a toast says to try again, and the list stays.
  if ([MWMRouter stopEditFailureCount] != failures)
    return;
  NSString * distance = [MWMAlongRouteSearch
      formattedDistance:MAX(0, [result distanceAheadForUserDistance:[MWMAlongRouteSearch distanceAlongRoute]])];
  [self dismissViewControllerAnimated:YES completion:nil];
  if (!alreadyStop)
    [MWMAlongRouteUndoBar showForResult:result title:title distance:distance];
}

- (void)longPress:(UILongPressGestureRecognizer *)recognizer
{
  if (recognizer.state != UIGestureRecognizerStateBegan)
    return;
  NSIndexPath * indexPath = [self.tableView indexPathForRowAtPoint:[recognizer locationInView:self.tableView]];
  MWMAlongRouteResult * result = indexPath ? [self resultAtIndexPath:indexPath] : nil;
  if (!result || IsPassed(result, self.userDistAlongM))
    return;
  [self dismissViewControllerAnimated:YES completion:^{ [MWMAlongRouteSearch showPlace:result]; }];
}

#pragma mark - UITableViewDataSource

- (NSInteger)tableView:(UITableView *)tableView numberOfRowsInSection:(NSInteger)section
{
  return static_cast<NSInteger>(self.rows.count);
}

- (UITableViewCell *)tableView:(UITableView *)tableView cellForRowAtIndexPath:(NSIndexPath *)indexPath
{
  MWMAlongRouteCell * cell = [tableView dequeueReusableCellWithIdentifier:@"row" forIndexPath:indexPath];
  [self configureCell:cell atIndexPath:indexPath];
  return cell;
}

- (void)configureCell:(MWMAlongRouteCell *)cell atIndexPath:(NSIndexPath *)indexPath
{
  MWMAlongRouteResult * r = [self resultAtIndexPath:indexPath];
  if (!r)
    return;
  BOOL const passed = IsPassed(r, self.userDistAlongM);
  cell.titleLabel.text = TitleText(r);
  cell.detailsLabel.text = DetailsText(r, self.userDistAlongM);
  cell.bestLabel.hidden = r != PickBest(self.rows, self.userDistAlongM);
  // Services on the other carriageway, and places just passed (they keep their row), are greyed.
  cell.contentView.alpha = (r.farCarriageway || passed) ? 0.5 : 1;
  cell.userInteractionEnabled = !passed;
  cell.accessibilityLabel =
      [NSString stringWithFormat:@"%@: %@, %@", L(@"placepage_add_stop"), cell.titleLabel.text, cell.detailsLabel.text];
}

#pragma mark - UITableViewDelegate

// Scrolling the rows is input: the sheet doesn't close under a finger.
- (void)scrollViewWillBeginDragging:(UIScrollView *)scrollView
{
  [self restartAutoClose];
}

- (CGFloat)tableView:(UITableView *)tableView heightForRowAtIndexPath:(NSIndexPath *)indexPath
{
  return UITableViewAutomaticDimension;
}

- (void)tableView:(UITableView *)tableView didSelectRowAtIndexPath:(NSIndexPath *)indexPath
{
  [tableView deselectRowAtIndexPath:indexPath animated:YES];
  MWMAlongRouteResult * result = [self resultAtIndexPath:indexPath];
  if (!result || IsPassed(result, self.userDistAlongM))
    return;
  if (result.farCarriageway)
    [self confirmFarSide:result];
  else
    [self addStop:result];
}

#pragma mark - MWMLocationObserver

- (void)onLocationUpdate:(CLLocation *)location
{
  if (![MWMAlongRouteSearch isAvailable])
  {
    [self close];
    return;
  }
  // Keeps "km ahead" current without searching again.
  [self updateVisibleCells];
}

#pragma mark - MWMFrameworkRouteBuilderObserver

- (void)processRouteBuilderEvent:(routing::RouterResultCode)code
                       countries:(storage::CountriesSet const &)absentCountries
{
  // A reroute (traffic, leaving the route) or a stop edit: the results belong to the old route.
  if (code == routing::RouterResultCode::NoError && [MWMAlongRouteSearch isAvailable])
    [self search];
}

@end
