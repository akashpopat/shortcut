#include "testing/testing.hpp"

#include "traffxml/traff_model.hpp"
#include "traffxml/traff_source.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace traff_source_tests
{
using namespace traffxml;
using namespace std;

class TestSourceManager : public TraffSourceManager
{
public:
  void GetActiveMwms(set<MwmSet::MwmId> & activeMwms) override { activeMwms.clear(); }
  void ReceiveFeed(TraffFeed const &) override {}
  void RegisterSource(unique_ptr<TraffSource> source) override { m_source = std::move(source); }
  bool IsTrafficEnabled() const override { return m_enabled; }
  bool IsRequestAllowed() const override { return m_enabled; }

  shared_ptr<TraffSource> m_source;
  atomic<bool> m_enabled = true;
};

// Answers requests in place of a TraFF server. A SUBSCRIBE waits until it is released.
class TestServer
{
public:
  TestServer()
  {
    HttpTraffSource::SetPostForTesting([this](string const &, string const & data) { return Answer(data); });
  }

  ~TestServer()
  {
    ReleaseSubscribe();
    HttpTraffSource::SetPostForTesting(nullptr);
  }

  void ReleaseSubscribe()
  {
    lock_guard<mutex> lock(m_mutex);
    m_subscribeReleased = true;
    m_cv.notify_all();
  }

  bool WaitForRequests(size_t count)
  {
    unique_lock<mutex> lock(m_mutex);
    return m_cv.wait_for(lock, chrono::seconds(10), [&] { return m_requests.size() >= count; });
  }

  vector<string> GetRequests()
  {
    lock_guard<mutex> lock(m_mutex);
    return m_requests;
  }

private:
  TraffResponse Answer(string const & data)
  {
    TraffResponse response;
    response.m_status = ResponseStatus::Ok;
    unique_lock<mutex> lock(m_mutex);
    m_requests.push_back(data);
    m_cv.notify_all();
    if (data.find("operation=\"SUBSCRIBE\"") != string::npos)
    {
      m_cv.wait_for(lock, chrono::seconds(10), [this] { return m_subscribeReleased; });
      response.m_subscriptionId = "s\"1&2";
    }
    return response;
  }

  mutex m_mutex;
  condition_variable m_cv;
  bool m_subscribeReleased = false;
  vector<string> m_requests;
};

bool HasOperation(string const & request, string const & operation)
{
  return request.find("operation=\"" + operation + "\"") != string::npos;
}

// S3 from the review of #370: traffic is disabled while a SUBSCRIBE is in flight. The subscription which arrives
// then is cancelled, and nothing is polled.
UNIT_TEST(HttpTraffSource_SubscriptionAfterDisableIsCancelled)
{
  TestServer server;
  TestSourceManager manager;
  HttpTraffSource::Create(manager, "https://traff.example.org/api");
  TEST(manager.m_source, ());

  manager.m_source->SubscribeOrChangeSubscription({});
  TEST(server.WaitForRequests(1), ());
  // TrafficManager::SetEnabled(false): no subscription ID yet, nothing to unsubscribe.
  manager.m_enabled = false;
  manager.m_source->Unsubscribe();
  server.ReleaseSubscribe();

  TEST(server.WaitForRequests(2), ());
  this_thread::sleep_for(chrono::milliseconds(300));
  auto const requests = server.GetRequests();
  TEST_EQUAL(requests.size(), 2, (requests));
  TEST(HasOperation(requests[0], "SUBSCRIBE"), (requests));
  TEST(HasOperation(requests[1], "UNSUBSCRIBE"), (requests));
  // N5: the subscription ID of the server is escaped.
  TEST(requests[1].find("subscription_id=\"s&quot;1&amp;2\"") != string::npos, (requests));

  // Disabled: no poll, no new subscription.
  manager.m_source->Poll();
  manager.m_source->SubscribeOrChangeSubscription({});
  this_thread::sleep_for(chrono::milliseconds(300));
  TEST_EQUAL(server.GetRequests().size(), 2, ());
  manager.m_source->Shutdown();
}

// N5 from the review of #370: no second SUBSCRIBE while one is in flight; the subscription is changed to the MWMs
// which became active meanwhile instead.
UNIT_TEST(HttpTraffSource_OneSubscribeAtATime)
{
  TestServer server;
  TestSourceManager manager;
  HttpTraffSource::Create(manager, "https://traff.example.org/api");

  manager.m_source->SubscribeOrChangeSubscription({});
  TEST(server.WaitForRequests(1), ());
  manager.m_source->SubscribeOrChangeSubscription({});
  this_thread::sleep_for(chrono::milliseconds(200));
  TEST_EQUAL(server.GetRequests().size(), 1, ());
  server.ReleaseSubscribe();

  // The change, then the poll after it.
  TEST(server.WaitForRequests(3), ());
  this_thread::sleep_for(chrono::milliseconds(300));
  auto const requests = server.GetRequests();
  TEST_EQUAL(requests.size(), 3, (requests));
  TEST(HasOperation(requests[1], "SUBSCRIPTION_CHANGE"), (requests));
  TEST(HasOperation(requests[2], "POLL"), (requests));
  manager.m_source->Shutdown();
}

UNIT_TEST(TraffSource_RedactUrlUserInfo)
{
  TEST_EQUAL(RedactUrlUserInfo("https://user:secret@traff.example.org/api"), "https://***@traff.example.org/api", ());
  TEST_EQUAL(RedactUrlUserInfo("https://traff.example.org/api?key=1"), "https://traff.example.org/api?key=1", ());
  TEST_EQUAL(RedactUrlUserInfo("https://traff.example.org/a@b"), "https://traff.example.org/a@b", ());
  TEST_EQUAL(RedactUrlUserInfo("https://u@h"), "https://***@h", ());
  TEST_EQUAL(RedactUrlUserInfo("no url"), "no url", ());
}
}  // namespace traff_source_tests
