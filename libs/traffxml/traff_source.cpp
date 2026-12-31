#include "traffxml/traff_source.hpp"

#include "traffxml/traff_model_xml.hpp"
#include "traffxml/traff_storage.hpp"

#include "geometry/rect2d.hpp"

#include "platform/platform.hpp"

#include <cctype>
#include <functional>
#include <string_view>
#include <thread>
#include <vector>

namespace traffxml
{
bool IsValidTraffServerUrl(std::string const & url)
{
  std::string_view constexpr kScheme = "https://";
  if (url.size() <= kScheme.size())
    return false;
  for (size_t i = 0; i < kScheme.size(); ++i)
    if (std::tolower(static_cast<unsigned char>(url[i])) != kScheme[i])
      return false;
  // A host must follow. Only a conservative set of URL characters is allowed: no whitespace or control
  // characters, and none of the shell metacharacters (" ' ` $ & % ^ | < > ; ! ( ) * \) which a command line
  // (e.g. cmd.exe in the desktop curl client) could interpret. Keep in sync with TrafficSettingsFragment.java.
  if (url[kScheme.size()] == '/')
    return false;
  std::string_view constexpr kAllowedPunctuation = "-._~:/?#[]@+,=";
  for (char const c : url)
  {
    auto const uc = static_cast<unsigned char>(c);
    if (!std::isalnum(uc) && kAllowedPunctuation.find(c) == std::string_view::npos)
      return false;
  }
  return true;
}

std::string RedactUrlUserInfo(std::string const & url)
{
  auto const schemeEnd = url.find("://");
  if (schemeEnd == std::string::npos)
    return url;
  auto const authorityBegin = schemeEnd + 3;
  auto const authorityEnd = url.find_first_of("/?#", authorityBegin);
  auto const at = url.rfind('@', authorityEnd == std::string::npos ? std::string::npos : authorityEnd - 1);
  if (at == std::string::npos || at < authorityBegin)
    return url;
  return url.substr(0, authorityBegin) + "***" + url.substr(at);
}

std::string EscapeXmlAttribute(std::string const & s)
{
  std::string result;
  result.reserve(s.size());
  for (char const c : s)
  {
    switch (c)
    {
    case '&': result += "&amp;"; break;
    case '<': result += "&lt;"; break;
    case '>': result += "&gt;"; break;
    case '"': result += "&quot;"; break;
    case '\'': result += "&apos;"; break;
    default: result += c;
    }
  }
  return result;
}

TraffSource::TraffSource(TraffSourceManager & manager) : m_manager(manager) {}

void TraffSource::SubscribeOrChangeSubscription(std::set<MwmSet::MwmId> const & mwms)
{
  // Traffic may have been disabled or paused since the caller checked.
  if (!m_manager.IsRequestAllowed())
    return;
  std::lock_guard<std::mutex> lock(m_mutex);
  if (!IsSubscribed())
    Subscribe(mwms);
  else
    ChangeSubscription(mwms);
}

void TraffSource::Shutdown()
{
  std::lock_guard<std::mutex> lock(m_callbackMutex);
  m_closed = true;
}

void TraffSource::SetPollInterval(std::chrono::seconds interval)
{
  m_pollInterval = interval;
  // Bring the next poll forward if it is now due sooner, unless a request is in flight (it reschedules).
  if (m_isWaitingForResponse)
    return;
  auto const next = std::chrono::steady_clock::now() + interval;
  auto current = m_nextRequestTime.load();
  while (next < current && !m_nextRequestTime.compare_exchange_weak(current, next))
  {}
}

std::string TraffSource::GetMwmFilters(std::set<MwmSet::MwmId> const & mwms)
{
  std::vector<m2::RectD> rects;
  for (auto mwmId : mwms)
    rects.push_back(mwmId.GetInfo()->m_bordersRect);
  return traffxml::FiltersToXml(rects);
}

void MockTraffSource::Create(TraffSourceManager & manager)
{
  std::unique_ptr<MockTraffSource> source = std::unique_ptr<MockTraffSource>(new MockTraffSource(manager));
  manager.RegisterSource(std::move(source));
}

MockTraffSource::MockTraffSource(TraffSourceManager & manager) : TraffSource(manager) {}

void MockTraffSource::Subscribe(std::set<MwmSet::MwmId> const & mwms)
{
  std::string filterList = GetMwmFilters(mwms);
  LOG(LINFO, ("Would subscribe to:\n", filterList));
  m_subscriptionId = "placeholder_subscription_id";
  m_nextRequestTime = std::chrono::steady_clock::now();  // would be in the future if we got a feed here
}

void MockTraffSource::ChangeSubscription(std::set<MwmSet::MwmId> const & mwms)
{
  if (!IsSubscribed())
    return;
  std::string filterList = GetMwmFilters(mwms);
  LOG(LINFO, ("Would change subscription", m_subscriptionId, "to:\n", filterList));
  m_nextRequestTime = std::chrono::steady_clock::now();  // would be in the future if we got a feed here
}

void MockTraffSource::Unsubscribe()
{
  std::lock_guard<std::mutex> lock(m_mutex);
  if (!IsSubscribed())
    return;
  LOG(LINFO, ("Would unsubscribe from", m_subscriptionId));
  m_subscriptionId.clear();
}

bool MockTraffSource::IsPollNeeded()
{
  return m_nextRequestTime.load() <= std::chrono::steady_clock::now();
}

void MockTraffSource::Poll()
{
  // std::string fileName("test_data/traff/PL-A18-Krzyzowa-Lipiany.xml");
  std::string fileName("test_data/traff/PL-A18-Krzyzowa-Lipiany-bidir.xml");
  // std::string fileName("test_data/traff/LT-A1-Vezaiciai-Endriejavas.xml");
  traffxml::LocalStorage storage(fileName);
  pugi::xml_document document;
  auto const load_result = storage.Load(document);
  if (!load_result)
    return;

  m_lastRequestTime = std::chrono::steady_clock::now();
  std::setlocale(LC_ALL, "en_US.UTF-8");
  traffxml::TraffFeed feed;
  if (traffxml::ParseTraff(document, std::nullopt /* dataSource */, feed))
  {
    m_lastResponseTime = std::chrono::steady_clock::now();
    m_nextRequestTime = std::chrono::steady_clock::now() + m_updateInterval;
    m_lastAvailability = Availability::IsAvailable;
    m_manager.ReceiveFeed(feed);
  }
  else
  {
    LOG(LWARNING, ("An error occurred parsing the TraFF feed"));
    m_lastAvailability = Availability::Error;
    /*
     * TODO how should we deal with future requests?
     * Static files usually don’t change.
     */
    m_nextRequestTime = std::chrono::steady_clock::now() + m_updateInterval;
  }
}

namespace
{
std::mutex g_postForTestingMutex;
HttpTraffSource::PostFn g_postForTesting;
}  // namespace

// static
void HttpTraffSource::SetPostForTesting(PostFn post)
{
  std::lock_guard<std::mutex> lock(g_postForTestingMutex);
  g_postForTesting = std::move(post);
}

TraffResponse HttpPost(std::string const & url, std::string data)
{
  {
    HttpTraffSource::PostFn post;
    {
      std::lock_guard<std::mutex> lock(g_postForTestingMutex);
      post = g_postForTesting;
    }
    if (post)
      return post(url, data);
  }

  platform::HttpClient request(url);
  request.SetBodyData(data, "application/xml");

  if (!request.RunHttpRequest() || request.ErrorCode() != 200)
  {
    TraffResponse result;
    result.m_status = ResponseStatus::InternalError;
    return result;
  }

  LOG(LDEBUG, ("Got response, status", request.ErrorCode()));

  TraffResponse result = ParseResponse(request.ServerResponse());
  return result;
}

void HttpTraffSource::Create(TraffSourceManager & manager, std::string const & url)
{
  std::unique_ptr<HttpTraffSource> source = std::unique_ptr<HttpTraffSource>(new HttpTraffSource(manager, url));
  manager.RegisterSource(std::move(source));
}

HttpTraffSource::HttpTraffSource(TraffSourceManager & manager, std::string const & url)
  : TraffSource(manager)
  , m_url(url)
{}

void HttpTraffSource::PostRequest(std::string data, void (HttpTraffSource::*onResponse)(TraffResponse const &))
{
  LOG(LDEBUG, ("Sending request:\n", data));

  // Shortcut: the thread must not use |this| unless the source still exists and has not been shut down. The source
  // can be removed (URL edited, traffic disabled) or the manager destroyed while a request waits for its response.
  std::weak_ptr<TraffSource> weakSelf = weak_from_this();
  threads::SimpleThread thread([weakSelf = std::move(weakSelf), url = m_url, data = std::move(data), onResponse]()
  {
    TraffResponse const response = HttpPost(url, data);
    if (!onResponse)
      return;
    auto const self = std::static_pointer_cast<HttpTraffSource>(weakSelf.lock());
    if (!self)
      return;
    std::lock_guard<std::mutex> lock(self->m_callbackMutex);
    if (self->m_closed)
      return;
    ((*self).*onResponse)(response);
  });
  thread.detach();
}

void HttpTraffSource::ScheduleNextPoll(bool success)
{
  if (success)
  {
    m_retriesCount = 0;
    m_nextRequestTime = std::chrono::steady_clock::now() + m_pollInterval.load();
    return;
  }
  // Exponential backoff: 2, 4, 8, ... times the poll interval, at most kMaxPollInterval.
  int const retries = std::min(++m_retriesCount, 5);
  auto const interval =
      std::min<std::chrono::steady_clock::duration>(m_pollInterval.load() * (1 << retries), kMaxPollInterval);
  m_nextRequestTime = std::chrono::steady_clock::now() + interval;
}

void HttpTraffSource::Close()
{
  std::string data;
  {
    std::lock_guard<std::mutex> lock(m_mutex);

    if (m_subscriptionId.empty())
      return;
    data = "<request operation=\"UNSUBSCRIBE\" subscription_id=\"" + EscapeXmlAttribute(m_subscriptionId) + "\"/>";
    m_subscriptionId.clear();
  }

  // No response handler: the source is removed right after Close().
  PostRequest(std::move(data), nullptr);
}

void HttpTraffSource::Subscribe(std::set<MwmSet::MwmId> const & mwms)
{
  // Called with m_mutex held. One subscribe request at a time: the subscription is changed to the MWMs which
  // became active meanwhile when it arrives.
  if (m_isSubscribing)
  {
    m_mwmsAfterSubscribe = mwms;
    return;
  }
  m_isSubscribing = true;
  m_mwmsAfterSubscribe.reset();
  std::string data =
      "<request operation=\"SUBSCRIBE\">\n<filter_list>\n" + GetMwmFilters(mwms) + "</filter_list>\n" + "</request>";
  // No polls while the subscription request is in flight; the response reschedules.
  m_isWaitingForResponse = true;
  m_nextRequestTime = std::chrono::steady_clock::now() + kMaxPollInterval;
  // TODO sometimes the request gets sent (and processed) twice
  PostRequest(std::move(data), &HttpTraffSource::OnSubscribeResponse);
}

void HttpTraffSource::OnFeedReceived(TraffFeed const & feed)
{
  m_lastResponseTime = std::chrono::steady_clock::now();
  m_lastAvailability = Availability::IsAvailable;
  m_manager.ReceiveFeed(feed);
}

void HttpTraffSource::OnSubscribeResponse(TraffResponse const & response)
{
  m_isWaitingForResponse = false;
  bool subscribed = false;
  std::optional<std::set<MwmSet::MwmId>> mwmsAfterSubscribe;
  {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_isSubscribing = false;
    std::swap(mwmsAfterSubscribe, m_mwmsAfterSubscribe);
  }
  if (response.m_status == ResponseStatus::Ok || response.m_status == ResponseStatus::PartiallyCovered)
  {
    if (response.m_subscriptionId.empty())
      LOG(LWARNING, ("Server replied with", response.m_status, "but subscription ID is empty; ignoring"));
    else
    {
      subscribed = true;
      m_resubscribeNeeded = false;
      {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_subscriptionId = response.m_subscriptionId;
        // TODO timeout
      }
      // Set before this check, the subscription ID is seen by the unsubscribing which disables traffic, or this check
      // sees that traffic is disabled: the subscription doesn't outlive traffic.
      if (!m_manager.IsTrafficEnabled())
      {
        LOG(LINFO, ("Traffic was disabled while subscribing, unsubscribing"));
        Unsubscribe();
        return;
      }
      if (mwmsAfterSubscribe && m_manager.IsRequestAllowed())
      {
        std::lock_guard<std::mutex> lock(m_mutex);
        ChangeSubscription(*mwmsAfterSubscribe);
        return;
      }
      if (response.m_feed && !response.m_feed.value().empty())
      {
        ScheduleNextPoll(true /* success */);
        OnFeedReceived(response.m_feed.value());
      }
      else
        Poll();
    }
  }
  else
    LOG(LWARNING, ("Subscribe request failed:", response.m_status));

  if (!subscribed)
  {
    // Shortcut: try again later (with backoff), see Poll().
    m_resubscribeNeeded = true;
    ScheduleNextPoll(false /* success */);
  }
}

void HttpTraffSource::ChangeSubscription(std::set<MwmSet::MwmId> const & mwms)
{
  // Called with m_mutex held (see TraffSource::SubscribeOrChangeSubscription()).
  std::string data = "<request operation=\"SUBSCRIPTION_CHANGE\" subscription_id=\"" +
                     EscapeXmlAttribute(m_subscriptionId) + "\">\n" + "<filter_list>\n" + GetMwmFilters(mwms) +
                     "</filter_list>\n" + "</request>";
  m_isWaitingForResponse = true;
  m_nextRequestTime = std::chrono::steady_clock::now() + kMaxPollInterval;
  PostRequest(std::move(data), &HttpTraffSource::OnChangeSubscriptionResponse);
}

void HttpTraffSource::OnChangeSubscriptionResponse(TraffResponse const & response)
{
  m_isWaitingForResponse = false;
  if (response.m_status == ResponseStatus::Ok || response.m_status == ResponseStatus::PartiallyCovered)
  {
    if (response.m_feed && !response.m_feed.value().empty())
    {
      ScheduleNextPoll(true /* success */);
      OnFeedReceived(response.m_feed.value());
    }
    else
      Poll();
  }
  else if (response.m_status == ResponseStatus::SubscriptionUnknown)
  {
    {
      std::lock_guard<std::mutex> lock(m_mutex);
      LOG(LWARNING, ("Change Subscription returned", response.m_status, " – removing subscription", m_subscriptionId));
      m_subscriptionId.clear();
    }
    m_resubscribeNeeded = true;
    ScheduleNextPoll(false /* success */);
  }
  else
  {
    LOG(LWARNING, ("Change Subscription request failed:", response.m_status));
    ScheduleNextPoll(false /* success */);
  }
}

void HttpTraffSource::Unsubscribe()
{
  std::string data;
  {
    std::lock_guard<std::mutex> lock(m_mutex);

    if (m_subscriptionId.empty())
      return;
    data = "<request operation=\"UNSUBSCRIBE\" subscription_id=\"" + EscapeXmlAttribute(m_subscriptionId) + "\"/>";
  }

  PostRequest(std::move(data), &HttpTraffSource::OnUnsubscribeResponse);
}

void HttpTraffSource::OnUnsubscribeResponse(TraffResponse const & response)
{
  if (response.m_status != ResponseStatus::Ok && response.m_status != ResponseStatus::SubscriptionUnknown)
    LOG(LWARNING, ("Unsubscribe returned", response.m_status, " – removing subscription"));
  {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_subscriptionId.clear();
  }
}

bool HttpTraffSource::IsPollNeeded()
{
  return m_nextRequestTime.load() <= std::chrono::steady_clock::now();
}

void HttpTraffSource::Poll()
{
  // Also called on the threads of responses, which may arrive after traffic was disabled or paused.
  if (!m_manager.IsRequestAllowed())
  {
    ScheduleNextPoll(true /* success */);
    return;
  }

  std::string data;
  {
    std::lock_guard<std::mutex> lock(m_mutex);

    if (m_subscriptionId.empty())
    {
      // Shortcut: renew a failed or lost subscription. Without this, nothing subscribed again until the active
      // MWMs changed or the app was resumed.
      if (!m_resubscribeNeeded || m_isSubscribing)
        return;
      std::set<MwmSet::MwmId> mwms;
      m_manager.GetActiveMwms(mwms);
      if (mwms.empty())
      {
        ScheduleNextPoll(true /* success */);
        return;
      }
      LOG(LINFO, ("Renewing the traffic subscription"));
      Subscribe(mwms);
      return;
    }
    data = "<request operation=\"POLL\" subscription_id=\"" + EscapeXmlAttribute(m_subscriptionId) + "\"/>";
  }

  // Don't poll again while this request is in flight (the HTTP timeout is 30 s); the response reschedules.
  m_isWaitingForResponse = true;
  m_lastRequestTime = std::chrono::steady_clock::now();
  m_nextRequestTime = std::chrono::steady_clock::now() + kMaxPollInterval;
  // TODO sometimes the request gets sent (and processed) twice
  PostRequest(std::move(data), &HttpTraffSource::OnPollResponse);
}

void HttpTraffSource::OnPollResponse(TraffResponse const & response)
{
  m_isWaitingForResponse = false;
  if (response.m_status == ResponseStatus::Ok)
  {
    // An empty feed is a success too: poll again after the normal interval, not after every wake-up.
    ScheduleNextPoll(true /* success */);
    if (response.m_feed && !response.m_feed.value().empty())
      OnFeedReceived(response.m_feed.value());
  }
  else if (response.m_status == ResponseStatus::SubscriptionUnknown)
  {
    m_resubscribeNeeded = true;
    ScheduleNextPoll(false /* success */);
    std::lock_guard<std::mutex> lock(m_mutex);
    LOG(LWARNING, ("Poll returned", response.m_status, " – removing subscription", m_subscriptionId));
    m_subscriptionId.clear();
  }
  else
  {
    ScheduleNextPoll(false /* success */);
    LOG(LWARNING, ("Poll returned", response.m_status));
  }
}
}  // namespace traffxml
