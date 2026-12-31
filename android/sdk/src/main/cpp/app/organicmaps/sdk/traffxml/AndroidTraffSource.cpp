#include "AndroidTraffSource.hpp"

#include "app/organicmaps/sdk/core/jni_helper.hpp"

#include "base/logging.hpp"

namespace traffxml
{
namespace
{
/// Logs and clears a pending Java exception, so the calling (possibly native) thread can go on using JNI.
/// The TraFF sources talk to other apps: a failure there must not take the app down.
/// @return true if there was an exception.
bool ClearJavaException(JNIEnv * env, char const * call)
{
  if (!env->ExceptionCheck())
    return false;
  env->ExceptionDescribe();  // Prints the stack trace to logcat and clears the exception.
  env->ExceptionClear();
  LOG(LWARNING, ("Java exception in TraFF source call", call));
  return true;
}
}  // namespace

void AndroidTraffSourceV0_7::Create(TraffSourceManager & manager)
{
  std::unique_ptr<AndroidTraffSourceV0_7> source =
      std::unique_ptr<AndroidTraffSourceV0_7>(new AndroidTraffSourceV0_7(manager));
  manager.RegisterSource(std::move(source));
}

AndroidTraffSourceV0_7::AndroidTraffSourceV0_7(TraffSourceManager & manager) : TraffSource(manager)
{
  JNIEnv * env = jni::GetEnv();

  static jclass const implClass = jni::GetGlobalClassRef(env, "app/organicmaps/sdk/traffxml/SourceImplV0_7");

  static jmethodID const implConstructor = jni::GetConstructorID(env, implClass, "(Landroid/content/Context;J)V");

  jlong nativeManager = reinterpret_cast<jlong>(&manager);

  jni::TScopedLocalRef const implObject(
      env, env->NewObject(implClass, implConstructor, android::Platform::Instance().GetContext(), nativeManager));
  CHECK(!ClearJavaException(env, "SourceImplV0_7()") && implObject.get(), ());

  m_implObject = env->NewGlobalRef(implObject.get());

  m_subscribeImpl = jni::GetMethodID(env, m_implObject, "subscribe", "(Ljava/lang/String;)V");
  m_unsubscribeImpl = jni::GetMethodID(env, m_implObject, "unsubscribe", "()V");
}

AndroidTraffSourceV0_7::~AndroidTraffSourceV0_7()
{
  jni::GetEnv()->DeleteGlobalRef(m_implObject);
}

void AndroidTraffSourceV0_7::Close()
{
  Unsubscribe();
}

void AndroidTraffSourceV0_7::Subscribe(std::set<MwmSet::MwmId> const & mwms)
{
  // Called with m_mutex held (see TraffSource::SubscribeOrChangeSubscription()).
  JNIEnv * env = jni::GetEnv();
  env->CallVoidMethod(m_implObject, m_subscribeImpl, nullptr);
  m_subscribed = !ClearJavaException(env, "SourceImplV0_7.subscribe()");
}

void AndroidTraffSourceV0_7::Unsubscribe()
{
  std::lock_guard<std::mutex> lock(m_mutex);
  // The Java side only unregisters its receiver if it is registered, so this is safe in any state (Close() after
  // a failed or no Subscribe()).
  JNIEnv * env = jni::GetEnv();
  env->CallVoidMethod(m_implObject, m_unsubscribeImpl);
  ClearJavaException(env, "SourceImplV0_7.unsubscribe()");
  m_subscribed = false;
}

void AndroidTraffSourceV0_8::Create(TraffSourceManager & manager, std::string const & packageId)
{
  std::unique_ptr<AndroidTraffSourceV0_8> source =
      std::unique_ptr<AndroidTraffSourceV0_8>(new AndroidTraffSourceV0_8(manager, packageId));
  manager.RegisterSource(std::move(source));
}

AndroidTraffSourceV0_8::AndroidTraffSourceV0_8(TraffSourceManager & manager, std::string const & packageId)
  : TraffSource(manager)
{
  JNIEnv * env = jni::GetEnv();

  static jclass const implClass = jni::GetGlobalClassRef(env, "app/organicmaps/sdk/traffxml/SourceImplV0_8");

  static jmethodID const implConstructor =
      jni::GetConstructorID(env, implClass, "(Landroid/content/Context;JLjava/lang/String;)V");

  jlong nativeManager = reinterpret_cast<jlong>(&manager);

  jni::TScopedLocalRef const jPackageId(env, jni::ToJavaString(env, packageId));
  jni::TScopedLocalRef const implObject(
      env, env->NewObject(implClass, implConstructor, android::Platform::Instance().GetContext(), nativeManager,
                          jPackageId.get()));
  CHECK(!ClearJavaException(env, "SourceImplV0_8()") && implObject.get(), ());

  m_implObject = env->NewGlobalRef(implObject.get());

  m_subscribeImpl = jni::GetMethodID(env, m_implObject, "subscribe", "(Ljava/lang/String;)V");
  m_changeSubscriptionImpl = jni::GetMethodID(env, m_implObject, "changeSubscription", "(Ljava/lang/String;)V");
  m_unsubscribeImpl = jni::GetMethodID(env, m_implObject, "unsubscribe", "()V");
}

AndroidTraffSourceV0_8::~AndroidTraffSourceV0_8()
{
  jni::GetEnv()->DeleteGlobalRef(m_implObject);
}

void AndroidTraffSourceV0_8::Close()
{
  Unsubscribe();
}

void AndroidTraffSourceV0_8::Subscribe(std::set<MwmSet::MwmId> const & mwms)
{
  // Called with m_mutex held (see TraffSource::SubscribeOrChangeSubscription()), often on the traffic thread,
  // which lives long: local references are deleted here, not when a Java call returns.
  JNIEnv * env = jni::GetEnv();
  std::string data = "<filter_list>\n" + GetMwmFilters(mwms) + "</filter_list>";

  jni::TScopedLocalRef const jData(env, jni::ToJavaString(env, data));
  env->CallVoidMethod(m_implObject, m_subscribeImpl, jData.get());
  // Subscribed means the receiver is registered and a subscription was asked for: the source answers with the
  // subscription ID later, and SourceImplV0_8.changeSubscription() asks again if there is none by then.
  m_subscribed = !ClearJavaException(env, "SourceImplV0_8.subscribe()");
}

void AndroidTraffSourceV0_8::ChangeSubscription(std::set<MwmSet::MwmId> const & mwms)
{
  // Called with m_mutex held (see TraffSource::SubscribeOrChangeSubscription()).
  JNIEnv * env = jni::GetEnv();
  std::string data = "<filter_list>\n" + GetMwmFilters(mwms) + "</filter_list>";

  jni::TScopedLocalRef const jData(env, jni::ToJavaString(env, data));
  env->CallVoidMethod(m_implObject, m_changeSubscriptionImpl, jData.get());
  ClearJavaException(env, "SourceImplV0_8.changeSubscription()");
}

void AndroidTraffSourceV0_8::Unsubscribe()
{
  std::lock_guard<std::mutex> lock(m_mutex);
  // The Java side only unsubscribes and unregisters what it has, so this is safe in any state.
  JNIEnv * env = jni::GetEnv();
  env->CallVoidMethod(m_implObject, m_unsubscribeImpl);
  ClearJavaException(env, "SourceImplV0_8.unsubscribe()");
  m_subscribed = false;
}
}  // namespace traffxml
