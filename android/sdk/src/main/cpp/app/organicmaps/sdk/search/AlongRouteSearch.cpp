// Shortcut: search along the route (GitHub issue #359), the JNI side of
// app.organicmaps.sdk.search.AlongRouteSearch. All calls come on the main (GUI) thread, and the core calls the
// listener there too. The listeners stay in Java, keyed by request id: the C++ callback only holds the id.

#include "app/organicmaps/sdk/Framework.hpp"
#include "app/organicmaps/sdk/UserMarkHelper.hpp"
#include "app/organicmaps/sdk/core/jni_helper.hpp"

#include "map/along_route_search.hpp"

#include "search/along_route.hpp"

#include "indexer/classificator.hpp"

#include "platform/localization.hpp"

#include "geometry/mercator.hpp"

#include "base/assert.hpp"
#include "base/logging.hpp"

#include "3party/opening_hours/opening_hours.hpp"

#include <ctime>
#include <vector>

namespace
{
namespace sar = search::along_route;

// Must match AlongRouteResult.OPEN_STATE_*.
jint constexpr kOpenStateUnknown = 0;
jint constexpr kOpenStateOpen = 1;
jint constexpr kOpenStateClosed = 2;
jint constexpr kOpenState24_7 = 3;

struct JavaRefs
{
  jclass m_searchClass = nullptr;
  jmethodID m_onUpdate = nullptr;
  jclass m_resultClass = nullptr;
  jmethodID m_resultCtor = nullptr;
};

// Looked up on the first call from Java, on the main thread, where the app class loader is available.
JavaRefs const & GetJavaRefs(JNIEnv * env)
{
  static JavaRefs const refs = [env]()
  {
    JavaRefs r;
    r.m_searchClass = jni::GetGlobalClassRef(env, "app/organicmaps/sdk/search/AlongRouteSearch");
    r.m_onUpdate = jni::GetStaticMethodID(env, r.m_searchClass, "onNativeUpdate",
                                          "(JJDIZ[Lapp/organicmaps/sdk/search/AlongRouteResult;)V");
    r.m_resultClass = jni::GetGlobalClassRef(env, "app/organicmaps/sdk/search/AlongRouteResult");
    r.m_resultCtor = jni::GetConstructorID(env, r.m_resultClass,
                                           "(Lapp/organicmaps/sdk/bookmarks/data/FeatureId;"
                                           "DDDDDDDDDZZZZII"
                                           "Ljava/lang/String;Ljava/lang/String;Ljava/lang/String;Ljava/lang/String;"
                                           "Ljava/lang/String;ILjava/lang/String;)V");
    return r;
  }();
  return refs;
}

// Evaluates OSM opening_hours with the existing osmoh evaluator (the same as the search results), at the time the
// user gets there. Like the search results, in the device time zone.
jint GetOpenStateAtArrival(std::string const & openingHours, double timeAheadS)
{
  if (openingHours.empty())
    return kOpenStateUnknown;
  osmoh::OpeningHours const oh(openingHours);
  if (!oh.IsValid())
    return kOpenStateUnknown;
  if (oh.IsTwentyFourHours())
    return kOpenState24_7;
  time_t const arrival = time(nullptr) + static_cast<time_t>(timeAheadS);
  switch (oh.GetInfo(arrival).state)
  {
  case osmoh::RuleState::Open: return kOpenStateOpen;
  case osmoh::RuleState::Closed: return kOpenStateClosed;
  case osmoh::RuleState::Unknown: return kOpenStateUnknown;
  }
  return kOpenStateUnknown;
}

std::string GetTypeName(uint32_t type)
{
  if (type == 0)
    return {};
  return platform::GetLocalizedTypeName(classif().GetReadableObjectName(type));
}

jobject ToJavaResult(JNIEnv * env, JavaRefs const & refs, sar::Result const & r)
{
  jni::TScopedLocalRef featureId(env, usermark_helper::CreateFeatureId(env, r.m_id));
  jni::TScopedLocalRef title(env, jni::ToJavaString(env, AlongRouteSearch::GetTitle(r)));
  jni::TScopedLocalRef name(env, jni::ToJavaString(env, r.m_name));
  jni::TScopedLocalRef brand(env, jni::ToJavaString(env, r.m_brand));
  jni::TScopedLocalRef typeName(env, jni::ToJavaString(env, GetTypeName(r.m_type)));
  jni::TScopedLocalRef openingHours(env, jni::ToJavaString(env, r.m_openingHours));
  jni::TScopedLocalRef chargeSockets(env, jni::ToJavaString(env, r.m_chargeSockets));
  auto const ll = mercator::ToLatLon(r.m_point);
  return env->NewObject(refs.m_resultClass, refs.m_resultCtor, featureId.get(), ll.m_lat, ll.m_lon, r.m_point.x,
                        r.m_point.y, r.m_distAlongM, r.m_distAheadM, r.m_timeAheadS, r.m_detourS, r.m_score,
                        static_cast<jboolean>(r.m_detourRefined), static_cast<jboolean>(r.m_farCarriageway),
                        static_cast<jboolean>(r.m_motorwayServices), static_cast<jboolean>(r.m_best),
                        static_cast<jint>(r.m_side), static_cast<jint>(r.m_type), title.get(), name.get(), brand.get(),
                        typeName.get(), openingHours.get(), GetOpenStateAtArrival(r.m_openingHours, r.m_timeAheadS),
                        chargeSockets.get());
}

void OnUpdate(AlongRouteSearch::Update const & update)
{
  JNIEnv * env = jni::GetEnv();
  auto const & refs = GetJavaRefs(env);
  jni::TScopedLocalObjectArrayRef results(
      env, jni::ToJavaArray(env, refs.m_resultClass, update.m_results,
                            [&refs](JNIEnv * env, sar::Result const & r) { return ToJavaResult(env, refs, r); }));
  env->CallStaticVoidMethod(
      refs.m_searchClass, refs.m_onUpdate, static_cast<jlong>(update.m_requestId), static_cast<jlong>(update.m_routeId),
      update.m_fromDistM, static_cast<jint>(update.m_status), static_cast<jboolean>(update.m_refining), results.get());
  jni::HandleJavaException(env);
}

AlongRouteSearch & GetSearch()
{
  return frm()->GetAlongRouteSearch();
}
}  // namespace

extern "C"
{
JNIEXPORT jlong JNICALL Java_app_organicmaps_sdk_search_AlongRouteSearch_nativeSearch(JNIEnv * env, jclass,
                                                                                      jint category, jdouble aheadM,
                                                                                      jdouble maxDetourS,
                                                                                      jint maxResults)
{
  if (category < 0 || category >= static_cast<jint>(sar::Category::Count))
  {
    LOG(LERROR, ("Bad category of a search along the route:", category));
    return 0;
  }
  GetJavaRefs(env);

  AlongRouteSearch::Request request;
  request.m_category = static_cast<sar::Category>(category);
  request.m_aheadM = aheadM;
  request.m_maxDetourS = maxDetourS;
  request.m_maxResults = static_cast<size_t>(maxResults);
  request.m_onUpdate = &OnUpdate;
  return static_cast<jlong>(GetSearch().Search(std::move(request)));
}

JNIEXPORT void JNICALL Java_app_organicmaps_sdk_search_AlongRouteSearch_nativeCancel(JNIEnv *, jclass)
{
  GetSearch().Cancel();
}

// Returns a negative value if the user is not on the route.
JNIEXPORT jdouble JNICALL Java_app_organicmaps_sdk_search_AlongRouteSearch_nativeGetDistanceAlongRoute(JNIEnv *, jclass)
{
  auto const dist = GetSearch().GetDistanceAlongRoute();
  return dist ? *dist : -1.0;
}

JNIEXPORT jboolean JNICALL Java_app_organicmaps_sdk_search_AlongRouteSearch_nativeAddStop(
    JNIEnv * env, jclass, jdouble mercatorX, jdouble mercatorY, jstring name, jstring brand, jint type)
{
  // AddStop() needs the point and what GetTitle() reads.
  sar::Result result;
  result.m_point = {mercatorX, mercatorY};
  result.m_name = jni::ToNativeString(env, name);
  result.m_brand = jni::ToNativeString(env, brand);
  result.m_type = static_cast<uint32_t>(type);
  return static_cast<jboolean>(GetSearch().AddStop(result));
}
}  // extern "C"
