#include "helpers.hpp"

#include "base/assert.hpp"

#include <cstdlib>
#include <ctime>

namespace platform::tests_support
{
time_t GetUnixtimeByDate(uint16_t year, Month month, uint8_t monthDay, uint8_t hours, uint8_t minutes)
{
  std::tm t{};
  t.tm_year = year - 1900;
  t.tm_mon = static_cast<int>(month) - 1;
  t.tm_mday = monthDay;
  t.tm_hour = hours;
  t.tm_min = minutes;
  // Let mktime() find out if DST is in effect at this local time. Zero-initialized tm_isdst means
  // "standard time", which shifts summer dates by an hour in time zones with DST.
  t.tm_isdst = -1;
  return std::mktime(&t);
}

namespace
{
void SetTz(char const * tz)
{
#ifdef OMIM_OS_WINDOWS
  _putenv_s("TZ", tz ? tz : "");
  _tzset();
#else
  if (tz)
    setenv("TZ", tz, 1 /* overwrite */);
  else
    unsetenv("TZ");
  tzset();
#endif
}
}  // namespace

ScopedTimeZone::ScopedTimeZone(char const * tz)
{
  if (char const * const oldTz = std::getenv("TZ"))
    m_oldTz = oldTz;
  SetTz(tz);
}

ScopedTimeZone::~ScopedTimeZone()
{
  SetTz(m_oldTz ? m_oldTz->c_str() : nullptr);
}

time_t GetUnixtimeByWeekday(uint16_t year, Month month, Weekday weekday, uint8_t hours, uint8_t minutes)
{
  int monthDay = 1;
  auto createUnixtime = [&]()
  {
    std::tm t{};
    t.tm_year = year - 1900;
    t.tm_mon = static_cast<int>(month) - 1;
    t.tm_mday = monthDay;
    t.tm_wday = static_cast<int>(weekday) - 1;
    t.tm_hour = hours;
    t.tm_min = minutes;
    t.tm_isdst = -1;  // See GetUnixtimeByDate().
    return std::mktime(&t);
  };

  for (; monthDay < 32; ++monthDay)
  {
    auto const unixtime = createUnixtime();
    auto const timeOut = std::localtime(&unixtime);
    if (timeOut->tm_wday == static_cast<int>(weekday) - 1)
      return unixtime;
  }

  UNREACHABLE();
}
}  // namespace platform::tests_support
