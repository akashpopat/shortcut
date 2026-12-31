#include "map/traffic_manager.hpp"

#include "drape_frontend/drape_engine.hpp"
#include "drape_frontend/traffic_generator.hpp"
#include "drape_frontend/visual_params.hpp"

#include "indexer/ftypes_matcher.hpp"
#include "indexer/scales.hpp"

#include "geometry/distance_on_sphere.hpp"
#include "geometry/mercator.hpp"

#include "platform/platform.hpp"

#include "routing/absent_regions_finder.hpp"

#include "traffxml/traff_model_xml.hpp"

#include "base/assert.hpp"
#include "base/logging.hpp"

using namespace std::chrono;

namespace
{
/** Poll interval for traffic data */
auto constexpr kUpdateInterval = minutes(1);

/**
 * Shortcut: how often the worker checks whether a source is due for a poll while traffic is active. Each source
 * polls at its own interval (1 min while navigating, 5 min otherwise, with backoff after errors).
 */
auto constexpr kPollCheckInterval = minutes(1);
auto constexpr kNavigatingPollInterval = minutes(1);
auto constexpr kDefaultPollInterval = minutes(5);

/** Subscriptions change only after the active MWMs have been stable this long (but at most kMaxDebounce late). */
auto constexpr kSubscriptionDebounce = seconds(5);
auto constexpr kMaxSubscriptionDebounce = seconds(30);

/** In the background and not navigating, unsubscribe after this long. */
auto constexpr kUnsubscribeAfterPause = minutes(10);

/**
 * Purge interval for expired traffic messages
 */
auto constexpr kPurgeInterval = minutes(1);

auto constexpr kOutdatedDataTimeout = minutes(5) + kUpdateInterval;
auto constexpr kNetworkErrorTimeout = minutes(20);

auto constexpr kMaxRetriesCount = 5;

/**
 * Interval at which the Drape engine gets traffic updates while messages are being processed.
 */
auto constexpr kDrapeUpdateInterval = seconds(10);

/**
 * Interval at which the traffic observer gets traffic updates while messages are being processed.
 */
auto constexpr kObserverUpdateInterval = minutes(1);

/**
 * Interval at which the message cache file is updated while messages are being processed.
 */
auto constexpr kStorageUpdateInterval = minutes(1);

/**
 * File name at which traffic data is persisted.
 */
auto constexpr kTrafficXMLFileName = "traffic.xml";

/**
 * Threshold by which viewport or user position can change without requiring the nessage queue to
 * be resorted.
 */
auto constexpr kPositionThreshold = 1000.0;
}  // namespace

TrafficManager::TrafficManager(DataSource & dataSource, CountryInfoGetterFn const & countryInfoGetter,
                               CountryParentNameGetterFn const & countryParentNameGetter,
                               GetMwmsByRectFn const & getMwmsByRectFn, size_t maxCacheSizeBytes,
                               routing::RoutingSession & routingSession)
  : m_dataSource(dataSource)
  , m_countryInfoGetterFn(countryInfoGetter)
  , m_countryParentNameGetterFn(countryParentNameGetter)
  , m_getMwmsByRectFn(getMwmsByRectFn)
  , m_routingSession(routingSession)
  , m_currentDataVersion(0)
  , m_state(TrafficState::Disabled)
  , m_isRunning(true)
  , m_isPaused(false)
  , m_thread(&TrafficManager::ThreadRoutine, this)
{
  CHECK(m_getMwmsByRectFn != nullptr, ());
  // A listener, not SetChangeSessionStateCallback(): that is the callback of RoutingManager, which clears the
  // alternative routes when a route is built. Added right away, on the thread which creates the framework, like
  // RoutingManager sets its callbacks.
  m_routingSession.AddChangeSessionStateListener([this](routing::SessionState previous, routing::SessionState current)
  { OnChangeRoutingSessionState(previous, current); });
}

TrafficManager::~TrafficManager()
{
#ifdef DEBUG
  {
    std::lock_guard<std::mutex> lock(m_mutex);
    ASSERT(!m_isRunning, ());
  }
#endif
}

void TrafficManager::Teardown()
{
  {
    std::lock_guard<std::mutex> lock(m_mutex);
    if (!m_isRunning)
      return;
    m_isRunning = false;
  }
  m_condition.notify_one();
  m_thread.join();

  // Requests still in flight must not call back into this manager once it is gone.
  std::lock_guard<std::mutex> lock(m_trafficSourceMutex);
  for (auto & source : m_trafficSources)
    source->Shutdown();
  m_trafficSources.clear();
}

std::map<std::string, traffxml::TraffMessage> TrafficManager::GetMessageCache()
{
  std::lock_guard<std::mutex> lock(m_mutex);
  return m_messageCache;
}

TrafficManager::TrafficState TrafficManager::GetState() const
{
  return m_state;
}

void TrafficManager::SetStateListener(TrafficStateChangedFn const & onStateChangedFn)
{
  m_onStateChangedFn = onStateChangedFn;
}

void TrafficManager::SetEnabled(bool enabled)
{
  /*
   * Whether to notify interested parties that traffic data has been updated.
   * In normal mode, this is done when we restore the cache from persistent storage and it holds messages
   * (determined based on the return value of RestoreCache()).
   * In test mode, we always notify when we have messages in the cache.
   * TODO is this behavior correct? can we simplify it?
   * We don’t send a notification in normal mode when storage has already been read (no need to restore),
   * even when the cache has messages – is that correct (or does it have unwanted side effects, such as
   * the messages remaining invisible until the next feed is received)?
   * We could simplify this by sending the notification after enabling whenever the cache is not empty
   * (after restoring from persistent storage, if this is needed).
   */
  bool notifyUpdate = IsTestMode() && !m_messageCache.empty();
  {
    std::lock_guard<std::mutex> lock(m_mutex);
    if (enabled == IsEnabled())
      return;
    // Shortcut: tell the routing session first, so updates already queued for it are dropped when disabling.
    m_routingSession.SetTrafficEnabled(enabled);
    if (enabled)
    {
      if (!m_traffDecoder)
        // deferred decoder initialization (requires maps to be loaded)
        m_traffDecoder = make_unique<traffxml::DefaultTraffDecoder>(m_dataSource, m_countryInfoGetterFn,
                                                                    m_countryParentNameGetterFn, m_messageCache);
      if (!m_storage && !IsTestMode())
      {
        m_storage = std::make_unique<traffxml::LocalStorage>(kTrafficXMLFileName);
        notifyUpdate = RestoreCache();
        m_lastStorageUpdate = steady_clock::now();
      }
    }
    ChangeState(enabled ? TrafficState::Enabled : TrafficState::Disabled);
  }
  m_condition.notify_one();

  m_drapeEngine.SafeCall(&df::DrapeEngine::EnableTraffic, enabled);

  if (enabled)
  {
    // The routing session state changes were skipped while traffic was off: get the MWMs of the route now.
    GetPlatform().RunTask(Platform::Thread::Gui, [this]()
    {
      auto const state = m_routingSessionState.load();
      OnChangeRoutingSessionState(state, state);
    });
    if (notifyUpdate)
      OnTrafficDataUpdate();
    else
      RecalculateSubscription(true);
    m_canSetMode = false;
  }
  else
  {
    Unsubscribe();
    m_routingSession.OnTrafficInfoClear();
  }
}

void TrafficManager::Clear()
{
  {
    std::lock_guard<std::mutex> lock(m_mutex);

    m_messageCache.clear();
    m_feedQueue.clear();
  }
  OnTrafficDataUpdate();
}

void TrafficManager::DeleteStoredMessages()
{
  {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_messageCache.clear();
    m_feedQueue.clear();
    m_allMwmColoring.clear();
    if (m_storage)
      m_storage->Reset();
    else if (!IsTestMode())
      traffxml::LocalStorage(kTrafficXMLFileName).Reset();
  }
  if (IsEnabled())
    OnTrafficDataUpdate();
}

void TrafficManager::DeleteMessage(std::string const & id)
{
  {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_messageCache.erase(id);
  }
  OnTrafficDataUpdate();
}

void TrafficManager::SetTrafficUpdateCallbackFn(TrafficUpdateCallbackFn && fn)
{
  m_trafficUpdateCallbackFn = std::move(fn);
}

void TrafficManager::SetDrapeEngine(ref_ptr<df::DrapeEngine> engine)
{
  m_drapeEngine.Set(engine);
}

void TrafficManager::SetCurrentDataVersion(int64_t dataVersion)
{
  m_currentDataVersion = dataVersion;
}

void TrafficManager::OnMwmDeregistered(platform::LocalCountryFile const & countryFile)
{
  // TODO we don’t need this any more (called by Framework::OnMapDeregistered())
}

void TrafficManager::OnDestroySurface()
{
  Pause();
}

void TrafficManager::OnRecoverSurface()
{
  Resume();
}

void TrafficManager::OnChangeRoutingSessionState(routing::SessionState previous, routing::SessionState current)
{
  // TODO assert we’re running on the UI thread
  LOG(LDEBUG, ("Routing session state changed from", previous, "to", current));

  m_routingSessionState = current;
  // Traffic off: nothing polls, and the MWMs of the route are needed only for subscriptions. GetAllRegions() below
  // may wait for the routing thread, and it logs the countries of the route. SetEnabled() gets the MWMs of the route.
  if (!IsEnabled())
    return;

  UpdatePollIntervals();
  // In the background, polling depends on whether we are navigating.
  m_condition.notify_one();

  /*
   * Filter based on session state (see routing_callbacks.hpp for states and transitions).
   *
   * GetAllRegions() seems to get fresh data during build (presumably also rebuild), which will be
   * available on the next state transition (to RouteNotStarted or OnRoute) and remain unchanged
   * until the next route (re)build. Therefore, calling GetAllRegions() when new state is one of
   * RouteNotStarted, OnRoute or RouteNoFollowing, and clearing MWMs when the new state is
   * NoValidRoute, and ignoring all other transitions, should work for our purposes.
   * There may be cases where we first calculate the route, then subscribe to the regions and only
   * then get notified about a traffic problem on the route, requiring us to recalculate.
   */
  routing::AbsentRegionsFinder::RegionsSetT mwmNames;
  if (current == routing::SessionState::RouteNotStarted || current == routing::SessionState::OnRoute ||
      current == routing::SessionState::RouteNoFollowing)
    /*
     * GetAllRegions() may block when run for the first time. This should happen during routing, so
     * the call here would always return cached results without blocking, causing no problems on the
     * UI thread.
     *
     * Note that this method is called before the state is updated internally, thus `GetAllRegions()`
     * and any other functions would still have `previous` as their state.
     */
    mwmNames = m_routingSession.GetAllRegions();
  else if (current == routing::SessionState::NoValidRoute)
    mwmNames.clear();
  else
    // for all other states, keep current set
    return;

  LOG(LDEBUG, ("Router MWMs:", mwmNames));

  std::set<MwmSet::MwmId> mwms;
  for (auto const & mwmName : mwmNames)
  {
    MwmSet::MwmId mwmId = m_dataSource.GetMwmIdByCountryFile(platform::CountryFile(mwmName));
    if (mwmId.IsAlive())
      mwms.insert(mwmId);
  }

  LOG(LDEBUG, ("MWM set:", mwms));

  {
    std::lock_guard<std::mutex> lock(m_mutex);

    if (mwms != m_activeRoutingMwms)
    {
      MarkActiveMwmsChanged();
      std::swap(mwms, m_activeRoutingMwms);

      if ((m_activeDrapeMwms.empty() && m_activePositionMwms.empty() && m_activeRoutingMwms.empty()) || !IsEnabled() ||
          IsInvalidState() || IsPausedAndNotNavigating())
        return;

      m_condition.notify_one();
    }
  }
}

void TrafficManager::RecalculateSubscription(bool forceRenewal)
{
  if (!IsEnabled() || IsPausedAndNotNavigating())
    return;

  if (m_currentModelView.second)
    UpdateViewport(m_currentModelView.first);
  if (m_currentPosition.second)
    UpdateMyPosition(m_currentPosition.first);

  {
    std::lock_guard<std::mutex> lock(m_mutex);

    /*
     * If UpdateViewport() or UpdateMyPosition() had changes, they would also have updated the
     * routing MWMs and reset m_activeMwmsChanged. If neither of them had changes and
     * m_activeMwmsChanged is true, it indicates changes in route MWMs which we need to process.
     * If `forceRenewal` is true, we set `m_activeMwmsChanged` to true in order to force renewal of
     * all subscriptions.
     */
    if (forceRenewal)
      MarkActiveMwmsChanged();
    if (m_activeMwmsChanged)
    {
      if ((m_activeDrapeMwms.empty() && m_activePositionMwms.empty() && m_activeRoutingMwms.empty()) ||
          IsInvalidState())
        return;

      m_condition.notify_one();
    }
  }
}

void TrafficManager::Invalidate(MwmSet::MwmId const & mwmId)
{
  auto const mwmRect = mwmId.GetInfo()->m_bordersRect;  // m2::RectD
  traffxml::TraffFeed invalidated;

  for (auto it = m_messageCache.begin(); it != m_messageCache.end();)
  {
    if (!it->second.m_location)
    {
      it++;
      continue;
    }

    bool isInvalid = false;

    // invalidate if decoded location uses a previous version of the MWM
    for (auto const & [decodedMwmId, coloring] : it->second.m_decoded)
      if (decodedMwmId.GetInfo()->GetCountryName() == mwmId.GetInfo()->GetCountryName())
        isInvalid = true;

    // invalidate if bounding rect of reference points intersects with bounding rect of MWM
    if (!isInvalid)
    {
      m2::RectD locationRect;
      for (auto const & point : {it->second.m_location.value().m_from, it->second.m_location.value().m_via,
                                 it->second.m_location.value().m_at, it->second.m_location.value().m_to})
        if (point)
          locationRect.Add(mercator::FromLatLon(point.value().m_coordinates));
      isInvalid = locationRect.IsIntersect(mwmRect);
    }

    if (isInvalid)
    {
      traffxml::TraffMessage message(it->second);
      message.m_decoded.clear();
      invalidated.push_back(message);
      it = m_messageCache.erase(it);
    }
    else
      ++it;
  }

  if (!invalidated.empty())
  {
    m_feedQueue.insert(m_feedQueue.begin(), invalidated);
    m_condition.notify_one();
  }
}

void TrafficManager::UpdateActiveMwms(m2::RectD const & rect, std::vector<MwmSet::MwmId> & lastMwmsByRect,
                                      std::set<MwmSet::MwmId> & activeMwms)
{
  auto mwms = m_getMwmsByRectFn(rect);
  if (lastMwmsByRect == mwms)
    return;
  lastMwmsByRect = mwms;

  {
    std::lock_guard<std::mutex> lock(m_mutex);
    MarkActiveMwmsChanged();
    activeMwms.clear();
    for (auto const & mwm : mwms)
      if (mwm.IsAlive())
        activeMwms.insert(mwm);

    if ((m_activeDrapeMwms.empty() && m_activePositionMwms.empty() && m_activeRoutingMwms.empty()) || !IsEnabled() ||
        IsInvalidState() || IsPausedAndNotNavigating())
      return;

    m_condition.notify_one();
  }
}

void TrafficManager::UpdateMyPosition(MyPosition const & myPosition)
{
  // Side of square around |myPosition|. Every mwm which is covered by the square
  // will get traffic info.
  double constexpr kSquareSideM = 5000.0;
  m_currentPosition = {myPosition, true /* initialized */};

  if (!m_currentPositionLazy.second ||
      (mercator::DistanceOnEarth(m_currentPositionLazy.first.m_position, myPosition.m_position) > kPositionThreshold))
  {
    m_isFeedQueueSortInvalid = true;
    m_currentPositionLazy = m_currentPosition;
  }

  if (!IsEnabled() || IsInvalidState() || IsPausedAndNotNavigating())
    return;

  m2::RectD const rect = mercator::RectByCenterXYAndSizeInMeters(myPosition.m_position, kSquareSideM / 2.0);
  // Request traffic.
  UpdateActiveMwms(rect, m_lastPositionMwmsByRect, m_activePositionMwms);
}

void TrafficManager::UpdateViewport(ScreenBase const & screen)
{
  m_currentModelView = {screen, true /* initialized */};

  if (!m_currentModelViewLazy.second || (mercator::DistanceOnEarth(m_currentModelViewLazy.first.ClipRect().Center(),
                                                                   screen.ClipRect().Center()) > kPositionThreshold))
  {
    m_isFeedQueueSortInvalid = true;
    m_currentModelViewLazy = m_currentModelView;
  }

  if (!IsEnabled() || IsInvalidState() || IsPausedAndNotNavigating())
    return;

  if (df::GetZoomLevel(screen.GetScale()) < df::kRoadClass0ZoomLevel)
    return;

  // Request traffic.
  UpdateActiveMwms(screen.ClipRect(), m_lastDrapeMwmsByRect, m_activeDrapeMwms);
}

void TrafficManager::SubscribeOrChangeSubscription()
{
  std::set<MwmSet::MwmId> activeMwms;

  if (m_activeMwmsChanged)
  {
    {
      std::lock_guard<std::mutex> lock(m_mutex);
      // Debounce: wait until the active MWMs have been stable for a moment (viewport panning, route changes).
      auto const now = steady_clock::now();
      if (now < m_activeMwmsLastChangeTime + kSubscriptionDebounce &&
          now < m_activeMwmsFirstChangeTime + kMaxSubscriptionDebounce)
        return;
      m_activeMwmsChanged = false;
      UniteActiveMwms(activeMwms);
    }

    {
      std::lock_guard<std::mutex> lock(m_trafficSourceMutex);
      for (auto & source : m_trafficSources)
        source->SubscribeOrChangeSubscription(activeMwms);
    }
  }
}

void TrafficManager::Unsubscribe()
{
  std::lock_guard<std::mutex> lock(m_trafficSourceMutex);
  for (auto & source : m_trafficSources)
    source->Unsubscribe();
}

bool TrafficManager::RestoreCache()
{
  ASSERT(m_storage, ("m_storage cannot be null"));
  pugi::xml_document document;
  if (!m_storage->Load(document))
  {
    LOG(LWARNING, ("Failed to reload cache from storage"));
    return false;
  }

  traffxml::TraffFeed feedIn;
  traffxml::TraffFeed feedOut;
  bool hasDecoded = false;
  bool hasUndecoded = false;
  if (traffxml::ParseTraff(document, m_dataSource, feedIn))
  {
    while (!feedIn.empty())
    {
      traffxml::TraffMessage message;
      std::swap(message, feedIn.front());
      feedIn.erase(feedIn.begin());

      if (!message.IsExpired(traffic::IsoTime::Now()))
      {
        if (!message.m_decoded.empty())
        {
          hasDecoded = true;
          // store message in cache
          m_messageCache.insert_or_assign(message.m_id, message);
        }
        else
        {
          hasUndecoded = true;
          // message needs decoding, prepare to enqueue
          feedOut.push_back(message);
        }
      }
    }
    if (!feedOut.empty())
      m_feedQueue.insert(m_feedQueue.begin(), feedOut);
    // update notification is caller’s responsibility
    return hasDecoded && !hasUndecoded;
  }
  else
  {
    LOG(LWARNING, ("An error occurred parsing the cache file"));
  }
  return false;
}

void TrafficManager::Poll()
{
  std::lock_guard<std::mutex> lock(m_trafficSourceMutex);
  for (auto & source : m_trafficSources)
    if (source->IsPollNeeded())
      source->Poll();
}

void TrafficManager::ReceiveFeed(traffxml::TraffFeed const & feed)
{
  {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_feedQueue.push_back(feed);
    m_isFeedQueueSortInvalid = true;
  }
  m_condition.notify_one();
}

void TrafficManager::RegisterSource(std::unique_ptr<traffxml::TraffSource> uniqueSource)
{
  // Shared before its first request, so the request can hold a weak reference to it.
  std::shared_ptr<traffxml::TraffSource> source = std::move(uniqueSource);
  source->SetPollInterval(IsNavigating() ? kNavigatingPollInterval : kDefaultPollInterval);

  if (IsEnabled())
  {
    std::set<MwmSet::MwmId> activeMwms;

    {
      std::lock_guard<std::mutex> lock(m_mutex);
      UniteActiveMwms(activeMwms);
    }

    if (!activeMwms.empty())
      source->SubscribeOrChangeSubscription(activeMwms);
  }

  {
    std::lock_guard<std::mutex> lock(m_trafficSourceMutex);
    m_trafficSources.push_back(std::move(source));
  }

  m_isPollNeeded = IsEnabled();
}

void TrafficManager::PurgeExpiredMessages()
{
  PurgeExpiredMessagesImpl();
  OnTrafficDataUpdate();
}

bool TrafficManager::PurgeExpiredMessagesImpl()
{
  std::lock_guard<std::mutex> lock(m_mutex);
  bool result = false;
  LOG(LDEBUG, ("before:", m_messageCache.size(), "message(s)"));
  traffic::IsoTime now = traffic::IsoTime::Now();
  for (auto it = m_messageCache.begin(); it != m_messageCache.end();)
    if (it->second.IsExpired(now))
    {
      it = m_messageCache.erase(it);
      result = true;
    }
    else
      ++it;
  LOG(LDEBUG, ("after:", m_messageCache.size(), "message(s)"));
  return result;
}

void TrafficManager::ConsolidateFeedQueue()
{
  std::lock_guard<std::mutex> lock(m_mutex);
  if (m_feedQueue.empty())
    return;
  for (size_t i = m_feedQueue.size() - 1; i <= 0; i--)
    for (size_t j = m_feedQueue.size() - 1; j <= 0; j--)
    {
      if (i == j)
        continue;
      for (auto it_i = m_feedQueue[i].begin(); it_i != m_feedQueue[i].end();)
        for (auto it_j = m_feedQueue[j].end(); it_j != m_feedQueue[j].end();)
          if (it_i->m_id == it_j->m_id)
          {
            // dupe, remove older
            if (it_i->m_updateTime < it_j->m_updateTime)
            {
              // standard case: i has the newer one
              ++it_i;
              it_j = m_feedQueue[j].erase(it_j);
            }
            else if (it_i->m_updateTime < it_j->m_updateTime)
            {
              // j has the newer one
              it_i = m_feedQueue[i].erase(it_i);
              ++it_j;
            }
            else if (i > j)
            {
              // same time, but feed i was received after j, keep i
              ++it_i;
              it_j = m_feedQueue[j].erase(it_j);
            }
            else
            {
              // same time, but feed j was received after i, keep j
              ASSERT(i != j, ());
              it_i = m_feedQueue[i].erase(it_i);
              ++it_j;
            }
          }
    }
  // remove empty feeds from the beginning of the queue
  while (!m_feedQueue.empty() && m_feedQueue.front().empty())
    m_feedQueue.erase(m_feedQueue.begin());
  // merge everything into the first vector
  for (size_t i = 1; i < m_feedQueue.size(); i++)
  {
    if (m_feedQueue[i].empty())
      continue;
    m_feedQueue[0].insert(m_feedQueue[0].end(), std::make_move_iterator(m_feedQueue[i].begin()),
                          std::make_move_iterator(m_feedQueue[i].end()));
    m_feedQueue[i].clear();
  }
  // remove empty feeds (any feeds after the first one are empty at this point)
  if (!m_feedQueue.empty())
  {
    if (!m_feedQueue.front().empty())
      m_feedQueue.resize(1);
    else
      m_feedQueue.clear();
  }
}

void TrafficManager::DecodeFirstMessage()
{
  traffxml::TraffMessage message;
  {
    // Lock the mutex while iterating over the feed queue
    std::lock_guard<std::mutex> lock(m_mutex);
    // remove empty feeds from the beginning of the queue
    while (!m_feedQueue.empty() && m_feedQueue.front().empty())
      m_feedQueue.erase(m_feedQueue.begin());
    // if we have no more feeds, return (nothing to do)
    if (m_feedQueue.empty())
      return;
    if (m_isFeedQueueSortInvalid && (m_currentPositionLazy.second || m_currentModelViewLazy.second))
    {
      std::sort(m_feedQueue.front().begin(), m_feedQueue.front().end(),
                [this](traffxml::TraffMessage const & a, traffxml::TraffMessage const & b)
      {
        // return a < b
        // put messages first which decode quickly: cancellations, and updates with same location
        if (a.m_cancellation)
          return !b.m_cancellation;
        else if (b.m_cancellation)
          return false;
        auto aIt = m_messageCache.find(a.m_id);
        auto bIt = m_messageCache.find(b.m_id);
        if ((aIt != m_messageCache.end()) && (aIt->second.m_location == a.m_location))
          return !((bIt != m_messageCache.end()) && (bIt->second.m_location == b.m_location));
        else if ((bIt != m_messageCache.end()) && (bIt->second.m_location == b.m_location))
          return false;
        // sort by shortest distance between reference point and position/viewport
        std::vector<ms::LatLon> locations;
        if (m_currentPositionLazy.second)
          locations.push_back(mercator::ToLatLon(m_currentPositionLazy.first.m_position));
        if (m_currentModelViewLazy.second)
          locations.push_back(mercator::ToLatLon(m_currentModelViewLazy.first.ClipRect().Center()));
        double aDist = 4.5e+7;
        double bDist = 4.5e+7;
        for (auto const & [message, dist] : {std::pair{a, std::ref(aDist)}, {b, std::ref(bDist)}})
        {
          // messages without location first
          if (!message.m_location)
          {
            dist.get() = 0;
            continue;
          }
          // for simplification, we are skipping the via point
          for (auto const & point :
               {message.m_location.value().m_from, message.m_location.value().m_at, message.m_location.value().m_to})
          {
            if (!point)
              continue;
            for (auto const & location : locations)
            {
              auto newdist = ms::DistanceOnEarth(point.value().m_coordinates, location);
              if (newdist < dist.get())
                dist.get() = newdist;
            }
          }
        }
        return aDist < bDist;
      });
      m_isFeedQueueSortInvalid = false;
    }
    // retrieve the first message from the first feed, remove it from the feed
    std::swap(message, m_feedQueue.front().front());
    m_feedQueue.front().erase(m_feedQueue.front().begin());
    // if the feed has no more messages, erase it (eager erase, as an empty queue is used as a condition later)
    if (m_feedQueue.front().empty())
      m_feedQueue.erase(m_feedQueue.begin());
  }

  {
    std::lock_guard<std::mutex> lock(m_mutex);

    // check if message is actually newer
    auto it = m_messageCache.find(message.m_id);
    bool process = (it == m_messageCache.end());
    if (!process)
      process = (it->second.m_updateTime < message.m_updateTime);
    if (!process)
    {
      LOG(LDEBUG, ("message", message.m_id, "is already in cache, skipping"));
      return;
    }
  }

  LOG(LDEBUG, (" ", message.m_id, ":", message));
  m_traffDecoder->DecodeMessage(message);
  {
    std::lock_guard<std::mutex> lock(m_mutex);

    // store message in cache
    m_messageCache.insert_or_assign(message.m_id, message);

    for (auto & replaced : message.m_replaces)
    {
      auto it = m_messageCache.find(replaced);
      if (it != m_messageCache.cend())
        m_messageCache.erase(it);
    }
  }
  /*
   * TODO detect if we can do a quick update:
   *  - new message which does not replace any existing message
   *  - coloring “wins” over replaced message:
   *    - contains all the segments of the previous message (always true when location is the same)
   *    - speed groups are the same or lower as in previous message (always true when all members of
   *      traffic impact are unchanged or have worsened) – for this purpose, closure is considered
   *      lower than any other speed group
   *  In this case, run:
   *      traffxml::MergeGlobalSimpleColoring(message.m_decoded, m_allMwmColoring);
   *  Otherwise, set a flag indicating we need to process coloring in full.
   */
}

void TrafficManager::ThreadRoutine()
{
  // initially, treat last purge and drape/observer update as having just happened
  auto lastPurged = steady_clock::now();
  m_lastDrapeUpdate = steady_clock::now();
  m_lastObserverUpdate = steady_clock::now();

  while (WaitForRequest())
  {
    bool unsubscribe = false;
    {
      std::lock_guard<std::mutex> lock(m_mutex);
      std::swap(unsubscribe, m_unsubscribeNeeded);
    }
    if (unsubscribe)
    {
      LOG(LINFO, ("In the background and not navigating for", kUnsubscribeAfterPause, ", unsubscribing"));
      Unsubscribe();
      continue;
    }

    if (!IsEnabled() || IsPausedAndNotNavigating())
      continue;

    /*
     * Whether to call OnTrafficDataUpdate() at the end of the current round.
     * The logic may fail to catch cases in which the first message in queue replaces another
     * message without changing coloring. This would usually occur in a larger feed, where other
     * messages would likely require an announcement, making this a minor issue. A single round
     * (after a timeout) with no messages expired and an empty queue would not trigger an update.
     */
    bool hasUpdates = false;

    if (!IsTestMode())
    {
      if (steady_clock::now() - lastPurged >= kPurgeInterval)
      {
        lastPurged = steady_clock::now();
        hasUpdates |= PurgeExpiredMessagesImpl();
      }

      LOG(LDEBUG, ("active MWMs changed:", m_activeMwmsChanged, ", poll needed:", m_isPollNeeded.load()));

      // this is a no-op if active MWMs have not changed
      SubscribeOrChangeSubscription();

      /*
       * Poll sources if needed.
       * m_isPollNeeded may be set by WaitForRequest() and set/unset by SubscribeOrChangeSubscription().
       */
      if (m_isPollNeeded)
      {
        m_lastResponseTime = steady_clock::now();
        m_isPollNeeded = false;
        Poll();
      }
    }
    LOG(LDEBUG, (m_feedQueue.size(), "feed(s) in queue"));

    // consolidate feed queue (remove older messages in favor of newer ones)
    ConsolidateFeedQueue();
    hasUpdates |= !m_feedQueue.empty();

    // decode one message and add it to the cache
    DecodeFirstMessage();

    // set new coloring for MWMs
    // `m_mutex` is obtained inside the method, no need to do it here
    if (hasUpdates)
      OnTrafficDataUpdate();

    // check if conditions have changed, rerender if necessary
    bool rerenderNeeded = false;
    {
      std::lock_guard<std::mutex> lock(m_mutex);
      auto lastElapsed = m_conditionChangeTimes.upper_bound(traffic::IsoTime::Now());
      rerenderNeeded = (m_conditionChangeTimes.begin() != lastElapsed);
      if (rerenderNeeded)
        m_conditionChangeTimes.erase(m_conditionChangeTimes.begin(),
                                     m_conditionChangeTimes.upper_bound(traffic::IsoTime::Now()));
    }
    if (rerenderNeeded)
      Rerender();
  }
  Unsubscribe();
}

bool TrafficManager::WaitForRequest()
{
  std::unique_lock<std::mutex> lock(m_mutex);

  // Shortcut: sleep until there is something to do. While traffic is disabled, or the app is in the background and
  // not navigating, the thread sleeps until woken (only waking once to unsubscribe after a long pause).
  while (true)
  {
    if (!m_isRunning)
      return false;

    auto const now = steady_clock::now();
    std::optional<steady_clock::time_point> deadline;
    auto const wakeAt = [&deadline](steady_clock::time_point time)
    {
      if (!deadline || time < *deadline)
        deadline = time;
    };

    if (IsEnabled() && !IsPausedAndNotNavigating())
    {
      if (!m_feedQueue.empty())
        return true;

      if (IsTestMode())
      {
        // Purging and condition changes are checked on every round.
        wakeAt(now + kUpdateInterval);
      }
      else
      {
        if (m_activeMwmsChanged)
        {
          auto const due = std::min(m_activeMwmsLastChangeTime + kSubscriptionDebounce,
                                    m_activeMwmsFirstChangeTime + kMaxSubscriptionDebounce);
          if (due <= now)
            return true;
          wakeAt(due);
        }

        auto const pollDue = m_lastPollCheckTime + kPollCheckInterval;
        if (pollDue <= now)
        {
          m_lastPollCheckTime = now;
          m_isPollNeeded = true;
          return true;
        }
        wakeAt(pollDue);
      }
    }
    else if (IsEnabled() && m_isPaused && !m_unsubscribedWhilePaused && !IsTestMode())
    {
      auto const due = m_pausedSince + kUnsubscribeAfterPause;
      if (due <= now)
      {
        m_unsubscribedWhilePaused = true;
        m_unsubscribeNeeded = true;
        return true;
      }
      wakeAt(due);
    }

    LOG(LDEBUG, ("Traffic worker waiting, enabled:", IsEnabled(), "paused:", m_isPaused.load()));
    if (deadline)
      m_condition.wait_until(lock, *deadline);
    else
      m_condition.wait(lock);
  }
}

void TrafficManager::Rerender()
{
  m_drapeEngine.SafeCall(&df::DrapeEngine::RegenerateTraffic);
}

void TrafficManager::OnTrafficDataUpdate()
{
  bool feedQueueEmpty = false;

  {
    std::lock_guard<std::mutex> lock(m_mutex);
    auto const currentTime = traffic::IsoTime::Now();
    feedQueueEmpty = m_feedQueue.empty();

    // rebuild condition change times from cache
    m_conditionChangeTimes.clear();
    for (auto const & [id, message] : m_messageCache)
    {
      if (message.m_startTime && (message.m_startTime.value() > currentTime))
        m_conditionChangeTimes.insert(message.m_startTime.value());
      if (message.m_endTime && (message.m_endTime.value() > currentTime))
        m_conditionChangeTimes.insert(message.m_endTime.value());
    }
  }
  // Whether to notify the Drape engine of the update.
  bool notifyDrape = (feedQueueEmpty);

  // Whether to notify the observer of the update.
  bool notifyObserver = (feedQueueEmpty);

  // Whether to update the cache file.
  bool updateStorage = (feedQueueEmpty);

  if (!feedQueueEmpty)
  {
    auto const currentTime = steady_clock::now();
    auto const drapeAge = currentTime - m_lastDrapeUpdate;
    auto const storageAge = currentTime - m_lastStorageUpdate;
    /*
     * TODO introduce “update pending“ flags, similar to assessment tool, to prevent backlogs?
     * Less critical here, as updates happen every 10 seconds to 1 minute, not after every message
     */
    notifyDrape = (drapeAge >= kDrapeUpdateInterval);
    updateStorage = (storageAge >= kStorageUpdateInterval);
    if (!IsObserverInhibited())
    {
      /*
       * To avoid resetting the route over and over again while building, inhibit periodic updates
       * to the router while a route is being built. Periodic updates will resume once the route is
       * fully built. During route calculation, traffic updates are sent only if the queue is empty.
       * TODO test this with TMC, where messages arrive one by one, or in short bursts, and the
       * queue may run empty multiple times while a route is being calculated.
       */
      auto const observerAge = currentTime - m_lastObserverUpdate;
      notifyObserver = (observerAge >= kObserverUpdateInterval);
    }
  }

  if (!m_storage || IsTestMode())
    updateStorage = false;

  if (updateStorage)
  {
    std::lock_guard<std::mutex> lock(m_mutex);

    pugi::xml_document document;

    traffxml::GenerateTraff(m_messageCache, document);
    if (!m_storage->Save(document))
      LOG(LWARNING, ("Storing message cache to file failed."));

    m_lastStorageUpdate = steady_clock::now();
  }

  if (m_trafficUpdateCallbackFn)
    m_trafficUpdateCallbackFn.value()(feedQueueEmpty);

  if (!notifyDrape && !notifyObserver)
    return;

  LOG(LINFO, ("Announcing traffic update, notifyDrape:", notifyDrape, "notifyObserver:", notifyObserver));

  /*
   * TODO introduce a flag to indicate we need to fully reprocess coloring, skip if it is false.
   * The flag would get set when messages get deleted (including any clear/purge operations),
   * or when a new message is added without indicating a simplified update in `DecodeFirstMessage()`.
   * When we reprocess coloring in full (the block below), reset this flag.
   */
  {
    std::lock_guard<std::mutex> lock(m_mutex);

    m_allMwmColoring.clear();
    for (auto const & [id, message] : m_messageCache)
      traffxml::MergeGlobalSimpleColoring(message.m_decoded, message.GetCondition(), m_allMwmColoring);
  }

  /*
   * Much of this code is copied and pasted together from old MWM code, with some minor adaptations:
   *
   * ForEachMwm (not the body) is from RequestTrafficData() (now RequestTrafficSubscription()),
   * modification: cycle over all MWMs (active or not).
   * Handling dead MWMs and traffic cache lookup is original code.
   * TrafficInfo construction is taken fron ThreadRoutine(), with modifications (different constructor).
   * The remainder of the loop is from OnTrafficDataResponse(traffic::TrafficInfo &&), with some modifications
   * (removed CacheEntry logic; deciding whether to notify a component and managing timestamps is original code).
   * Existing coloring deletion (if there is no new coloring) is original code.
   */
  ForEachMwm([this, notifyDrape, notifyObserver](std::shared_ptr<MwmInfo> info)
  {
    std::lock_guard<std::mutex> lock(m_mutex);

    if (info->GetCountryName().starts_with(WORLD_FILE_NAME))
      return;

    MwmSet::MwmId const mwmId(info);

    auto tcit = m_allMwmColoring.find(mwmId);
    if (!mwmId.IsAlive())
    {
      // MWM was deleted or replaced during decoding
      if (tcit != m_allMwmColoring.end())
        m_allMwmColoring.erase(tcit);
      return;
    }
    if (tcit != m_allMwmColoring.end())
    {
      traffic::TrafficInfo::Coloring coloring = tcit->second;
      LOG(LINFO, ("Setting new coloring for", mwmId, "with", coloring.m_unconditional.size(), "unconditional entries,",
                  coloring.m_conditional.size(), "conditions"));
      traffic::TrafficInfo info(mwmId, std::move(coloring));

      if (notifyDrape)
      {
        /*
         * TODO calling ClearTrafficCache before UpdateTraffic is a workaround for a bug in the
         * Drape engine: some segments found in the old coloring but not in the new one may get
         * left behind. This was not a problem for MapsWithMe as the set of segments never
         * changed, but is an issue wherever the segment set is dynamic. Workaround is to clear
         * before sending an update. Ultimately, the processing logic for UpdateTraffic needs to
         * be fixed.
         * See https://codeberg.org/comaps/comaps/issues/5515
         */
        m_drapeEngine.SafeCall(&df::DrapeEngine::ClearTrafficCache, static_cast<MwmSet::MwmId const &>(mwmId));
        m_drapeEngine.SafeCall(&df::DrapeEngine::UpdateTraffic, static_cast<traffic::TrafficInfo const &>(info));
        m_lastDrapeUpdate = steady_clock::now();
      }

      if (notifyObserver)
      {
        // Update traffic colors for routing.
        m_routingSession.OnTrafficInfoAdded(std::move(info));
        m_lastObserverUpdate = steady_clock::now();
      }
    }
    else
    {
      if (notifyDrape)
      {
        m_drapeEngine.SafeCall(&df::DrapeEngine::ClearTrafficCache, static_cast<MwmSet::MwmId const &>(mwmId));
        m_lastDrapeUpdate = steady_clock::now();
      }

      if (notifyObserver)
      {
        // Update traffic colors for routing.
        m_routingSession.OnTrafficInfoRemoved(mwmId);
        m_lastObserverUpdate = steady_clock::now();
      }
    }
  });
}

void TrafficManager::GetActiveMwms(std::set<MwmSet::MwmId> & activeMwms)
{
  std::lock_guard<std::mutex> lock(m_mutex);
  UniteActiveMwms(activeMwms);
}

void TrafficManager::UniteActiveMwms(std::set<MwmSet::MwmId> & activeMwms) const
{
  activeMwms.insert(m_activeDrapeMwms.cbegin(), m_activeDrapeMwms.cend());
  activeMwms.insert(m_activePositionMwms.cbegin(), m_activePositionMwms.cend());
  activeMwms.insert(m_activeRoutingMwms.cbegin(), m_activeRoutingMwms.cend());
}

bool TrafficManager::IsEnabled() const
{
  return m_state != TrafficState::Disabled;
}

void TrafficManager::SetHttpTraffSource(bool enabled, std::string const & url)
{
  if (IsTestMode())
    return;

  {
    std::lock_guard<std::mutex> lock(m_trafficSourceMutex);

    for (auto it = m_trafficSources.begin(); it != m_trafficSources.end();)
      if (traffxml::HttpTraffSource * httpSource = dynamic_cast<traffxml::HttpTraffSource *>(it->get()))
      {
        httpSource->Close();
        httpSource->Shutdown();
        it = m_trafficSources.erase(it);
      }
      else
        ++it;
  }
  // Shortcut: there is no default server, an empty URL means no HTTP source, and only HTTPS is accepted.
  if (!enabled || url.empty())
    return;
  if (!traffxml::IsValidTraffServerUrl(url))
  {
    LOG(LWARNING, ("Ignoring traffic server URL, only https:// URLs are allowed:", traffxml::RedactUrlUserInfo(url)));
    return;
  }
  traffxml::HttpTraffSource::Create(*this, url);
}

void TrafficManager::RemoveTraffSourceIf(std::function<bool(traffxml::TraffSource *)> const & pred)
{
  std::lock_guard<std::mutex> lock(m_trafficSourceMutex);

  for (auto it = m_trafficSources.begin(); it != m_trafficSources.end();)
    if (pred(it->get()))
    {
      (*it)->Shutdown();
      it = m_trafficSources.erase(it);
    }
    else
      ++it;
}

bool TrafficManager::IsInvalidState() const
{
  return m_state == TrafficState::NetworkError;
}

void TrafficManager::ChangeState(TrafficState newState)
{
  if (m_state == newState)
    return;

  m_state = newState;

  GetPlatform().RunTask(Platform::Thread::Gui, [this, newState]()
  {
    if (m_onStateChangedFn != nullptr)
      m_onStateChangedFn(newState);
  });
}

void TrafficManager::OnEnterForeground()
{
  Resume();
}

void TrafficManager::OnEnterBackground()
{
  Pause();
}

void TrafficManager::Pause()
{
  {
    std::lock_guard<std::mutex> lock(m_mutex);
    if (!m_isPaused)
      m_pausedSince = steady_clock::now();
    m_isPaused = true;
  }
  m_condition.notify_one();
}

void TrafficManager::Resume()
{
  if (!m_isPaused)
    return;

  bool resubscribe = false;
  {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_isPaused = false;
    resubscribe = m_unsubscribedWhilePaused;
    m_unsubscribedWhilePaused = false;
  }
  RecalculateSubscription(resubscribe /* forceRenewal */);
  m_condition.notify_one();
}

bool TrafficManager::IsNavigating() const
{
  switch (m_routingSessionState.load())
  {
  case routing::SessionState::OnRoute:
  case routing::SessionState::OffRoute:
  case routing::SessionState::RouteNeedsRebuild:
  case routing::SessionState::RouteRebuilding: return true;
  default: return false;
  }
}

void TrafficManager::MarkActiveMwmsChanged()
{
  auto const now = steady_clock::now();
  if (!m_activeMwmsChanged)
    m_activeMwmsFirstChangeTime = now;
  m_activeMwmsLastChangeTime = now;
  m_activeMwmsChanged = true;
}

void TrafficManager::UpdatePollIntervals()
{
  auto const interval = IsNavigating() ? kNavigatingPollInterval : kDefaultPollInterval;
  std::lock_guard<std::mutex> lock(m_trafficSourceMutex);
  for (auto & source : m_trafficSources)
    source->SetPollInterval(interval);
}

void TrafficManager::SetSimplifiedColorScheme(bool simplified)
{
  m_hasSimplifiedColorScheme = simplified;
  m_drapeEngine.SafeCall(&df::DrapeEngine::SetSimplifiedTrafficColors, simplified);
}

void TrafficManager::SetTestMode()
{
  if (!m_canSetMode)
  {
    LOG(LWARNING, ("Mode cannot be set once the traffic manager has been enabled"));
    return;
  }
  m_mode = Mode::Test;
}

std::string DebugPrint(TrafficManager::TrafficState state)
{
  switch (state)
  {
  case TrafficManager::TrafficState::Disabled: return "Disabled";
  case TrafficManager::TrafficState::Enabled: return "Enabled";
  case TrafficManager::TrafficState::WaitingData: return "WaitingData";
  case TrafficManager::TrafficState::Outdated: return "Outdated";
  case TrafficManager::TrafficState::NoData: return "NoData";
  case TrafficManager::TrafficState::NetworkError: return "NetworkError";
  case TrafficManager::TrafficState::ExpiredData: return "ExpiredData";
  case TrafficManager::TrafficState::ExpiredApp: return "ExpiredApp";
  default: ASSERT(false, ("Unknown state"));
  }
  return "Unknown";
}
