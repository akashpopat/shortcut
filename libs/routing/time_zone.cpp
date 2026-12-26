#include "routing/time_zone.hpp"

#include "base/assert.hpp"

#include <cstddef>
#include <iterator>
#include <unordered_map>

namespace routing
{
namespace
{
int64_t constexpr kSecondsInDay = 24 * 60 * 60;

bool IsLeapYear(int year)
{
  return year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
}

int DaysInMonth(int year, int month)
{
  static int constexpr kDays[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  return month == 2 && IsLeapYear(year) ? 29 : kDays[month - 1];
}

/// @return Days from 1970-01-01 to the date of the proleptic Gregorian calendar. |month| is 1..12.
/// See "days_from_civil" in http://howardhinnant.github.io/date_algorithms.html
int64_t DaysFromCivil(int64_t year, int month, int day)
{
  year -= month <= 2;
  int64_t const era = (year >= 0 ? year : year - 399) / 400;
  int64_t const yearOfEra = year - era * 400;
  int64_t const dayOfYear = (153 * (month > 2 ? month - 3 : month + 9) + 2) / 5 + day - 1;
  int64_t const dayOfEra = yearOfEra * 365 + yearOfEra / 4 - yearOfEra / 100 + dayOfYear;
  return era * 146097 + dayOfEra - 719468;
}

/// Inverse of DaysFromCivil(), see "civil_from_days" at the same page.
void CivilFromDays(int64_t days, int64_t & year, int & month, int & day)
{
  days += 719468;
  int64_t const era = (days >= 0 ? days : days - 146096) / 146097;
  int64_t const dayOfEra = days - era * 146097;
  int64_t const yearOfEra = (dayOfEra - dayOfEra / 1460 + dayOfEra / 36524 - dayOfEra / 146096) / 365;
  int64_t const dayOfYear = dayOfEra - (365 * yearOfEra + yearOfEra / 4 - yearOfEra / 100);
  int64_t const monthFromMarch = (5 * dayOfYear + 2) / 153;
  day = static_cast<int>(dayOfYear - (153 * monthFromMarch + 2) / 5 + 1);
  month = static_cast<int>(monthFromMarch < 10 ? monthFromMarch + 3 : monthFromMarch - 9);
  year = yearOfEra + era * 400 + (month <= 2);
}

int64_t FloorDiv(int64_t a, int64_t b)
{
  return a / b - (a % b < 0);
}

/// @return Day of week of the day number |days| from 1970-01-01, 0 is Sunday.
int WeekdayFromDays(int64_t days)
{
  return static_cast<int>(((days + 4) % 7 + 7) % 7);
}

/// Broken-down time of |seconds| from 1970-01-01 00:00:00 without any time zone.
std::tm MakeTm(int64_t seconds)
{
  int64_t const days = FloorDiv(seconds, kSecondsInDay);
  auto const secondsOfDay = static_cast<int>(seconds - days * kSecondsInDay);

  int64_t year;
  int month, day;
  CivilFromDays(days, year, month, day);

  std::tm tm{};
  tm.tm_sec = secondsOfDay % 60;
  tm.tm_min = secondsOfDay / 60 % 60;
  tm.tm_hour = secondsOfDay / 3600;
  tm.tm_mday = day;
  tm.tm_mon = month - 1;
  tm.tm_year = static_cast<int>(year - 1900);
  tm.tm_wday = WeekdayFromDays(days);
  tm.tm_yday = static_cast<int>(days - DaysFromCivil(year, 1, 1));
  return tm;
}

bool ParseNumber(std::string_view & s, int & number)
{
  size_t i = 0;
  number = 0;
  while (i < s.size() && i < 3 && s[i] >= '0' && s[i] <= '9')
    number = number * 10 + (s[i++] - '0');
  s.remove_prefix(i);
  return i > 0;
}

bool SkipChar(std::string_view & s, char c)
{
  if (s.empty() || s.front() != c)
    return false;
  s.remove_prefix(1);
  return true;
}

/// Parses "[+-]hh[:mm[:ss]]".
bool ParseTime(std::string_view & s, int32_t & seconds)
{
  bool const negative = SkipChar(s, '-');
  if (!negative)
    SkipChar(s, '+');

  int hours = 0, minutes = 0, secs = 0;
  if (!ParseNumber(s, hours))
    return false;
  if (SkipChar(s, ':'))
  {
    if (!ParseNumber(s, minutes))
      return false;
    if (SkipChar(s, ':') && !ParseNumber(s, secs))
      return false;
  }
  if (hours > 167 || minutes > 59 || secs > 59)
    return false;

  seconds = hours * 3600 + minutes * 60 + secs;
  if (negative)
    seconds = -seconds;
  return true;
}

/// Skips a name of time: "<+0530>" or at least three letters.
bool SkipName(std::string_view & s)
{
  if (SkipChar(s, '<'))
  {
    auto const end = s.find('>');
    if (end == std::string_view::npos || end == 0)
      return false;
    s.remove_prefix(end + 1);
    return true;
  }

  size_t i = 0;
  while (i < s.size() && ((s[i] >= 'a' && s[i] <= 'z') || (s[i] >= 'A' && s[i] <= 'Z')))
    ++i;
  s.remove_prefix(i);
  return i >= 3;
}

struct MwmZonesRecord
{
  char const * m_mwmName;
  /// POSIX TZ strings: of the largest part of the region first, then of other parts if any.
  char const * m_zones[3];
};

MwmZonesRecord constexpr kMwmTimeZones[] = {
#include "routing/mwm_time_zones.inc"
};
}  // namespace

// TimeZone::Transition ----------------------------------------------------------------------------
int64_t TimeZone::Transition::GetSecondsFromYearStart(int year) const
{
  int64_t dayOfYear = 0;
  switch (m_type)
  {
  case Type::MonthWeekDay:
  {
    int64_t const yearStart = DaysFromCivil(year, 1, 1);
    int64_t const monthStart = DaysFromCivil(year, m_month, 1);
    int day = 1 + (m_day - WeekdayFromDays(monthStart) + 7) % 7 + (m_week - 1) * 7;
    if (day > DaysInMonth(year, m_month))
      day -= 7;
    dayOfYear = monthStart - yearStart + day - 1;
    break;
  }
  case Type::JulianNoLeap:
    dayOfYear = m_day - 1;
    if (IsLeapYear(year) && m_day > 31 + 28)
      ++dayOfYear;
    break;
  case Type::ZeroBasedDay: dayOfYear = m_day; break;
  }
  return dayOfYear * kSecondsInDay + m_time;
}

bool TimeZone::Transition::operator==(Transition const & rhs) const
{
  return m_type == rhs.m_type && m_month == rhs.m_month && m_week == rhs.m_week && m_day == rhs.m_day &&
         m_time == rhs.m_time;
}

// TimeZone ----------------------------------------------------------------------------------------
// static
bool TimeZone::ParseTransition(std::string_view & s, Transition & transition)
{
  int month = 0, week = 0, day = 0;
  if (SkipChar(s, 'M'))
  {
    if (!ParseNumber(s, month) || !SkipChar(s, '.') || !ParseNumber(s, week) || !SkipChar(s, '.') ||
        !ParseNumber(s, day))
    {
      return false;
    }
    if (month < 1 || month > 12 || week < 1 || week > 5 || day > 6)
      return false;
    transition.m_type = Transition::Type::MonthWeekDay;
  }
  else if (SkipChar(s, 'J'))
  {
    if (!ParseNumber(s, day) || day < 1 || day > 365)
      return false;
    transition.m_type = Transition::Type::JulianNoLeap;
  }
  else
  {
    if (!ParseNumber(s, day) || day > 365)
      return false;
    transition.m_type = Transition::Type::ZeroBasedDay;
  }

  transition.m_month = static_cast<uint8_t>(month);
  transition.m_week = static_cast<uint8_t>(week);
  transition.m_day = static_cast<uint16_t>(day);
  transition.m_time = 2 * 60 * 60;
  return !SkipChar(s, '/') || ParseTime(s, transition.m_time);
}

// static
std::optional<TimeZone> TimeZone::Parse(std::string_view s)
{
  TimeZone zone;

  // Offsets of POSIX TZ are positive to the west of Greenwich, we keep them positive to the east.
  int32_t offset = 0;
  if (!SkipName(s) || !ParseTime(s, offset))
    return {};
  zone.m_stdOffset = -offset;
  if (s.empty())
    return zone;

  if (!SkipName(s))
    return {};
  zone.m_hasDst = true;
  zone.m_dstOffset = zone.m_stdOffset + 60 * 60;
  if (!s.empty() && s.front() != ',')
  {
    if (!ParseTime(s, offset))
      return {};
    zone.m_dstOffset = -offset;
  }

  if (!SkipChar(s, ',') || !ParseTransition(s, zone.m_dstStart) || !SkipChar(s, ',') ||
      !ParseTransition(s, zone.m_dstEnd) || !s.empty())
  {
    return {};
  }
  return zone;
}

int32_t TimeZone::GetUtcOffset(time_t utc) const
{
  if (!m_hasDst)
    return m_stdOffset;

  // Both transitions of a year are far from its ends, so the year of standard time is good.
  int64_t year;
  int month, day;
  CivilFromDays(FloorDiv(static_cast<int64_t>(utc) + m_stdOffset, kSecondsInDay), year, month, day);
  int64_t const yearStart = DaysFromCivil(year, 1, 1) * kSecondsInDay;

  // The DST starts at a moment of standard time and ends at a moment of daylight saving time.
  int64_t const dstStart = yearStart + m_dstStart.GetSecondsFromYearStart(static_cast<int>(year)) - m_stdOffset;
  int64_t const dstEnd = yearStart + m_dstEnd.GetSecondsFromYearStart(static_cast<int>(year)) - m_dstOffset;

  bool isDst;
  if (dstStart < dstEnd)
    isDst = dstStart <= utc && utc < dstEnd;  // Northern hemisphere.
  else
    isDst = !(dstEnd <= utc && utc < dstStart);  // Southern hemisphere: the DST includes the New Year.
  return isDst ? m_dstOffset : m_stdOffset;
}

std::tm TimeZone::ToLocalTime(time_t utc) const
{
  int32_t const offset = GetUtcOffset(utc);
  std::tm tm = MakeTm(static_cast<int64_t>(utc) + offset);
  tm.tm_isdst = m_hasDst && offset == m_dstOffset && m_dstOffset != m_stdOffset;
  return tm;
}

bool TimeZone::operator==(TimeZone const & rhs) const
{
  if (m_stdOffset != rhs.m_stdOffset || m_hasDst != rhs.m_hasDst)
    return false;
  return !m_hasDst || (m_dstOffset == rhs.m_dstOffset && m_dstStart == rhs.m_dstStart && m_dstEnd == rhs.m_dstEnd);
}

// Functions ---------------------------------------------------------------------------------------
MwmTimeZones const * GetMwmTimeZones(std::string_view mwmName)
{
  // Initialization of a static local variable is thread safe, the map is never changed after it.
  static auto const kZones = []
  {
    std::unordered_map<std::string_view, MwmTimeZones> zones;
    zones.reserve(std::size(kMwmTimeZones));
    for (auto const & record : kMwmTimeZones)
    {
      auto const main = TimeZone::Parse(record.m_zones[0]);
      ASSERT(main, (record.m_mwmName));
      if (!main)
        continue;

      MwmTimeZones mwmZones;
      mwmZones.m_main = *main;
      size_t otherCount = 0;
      for (size_t i = 1; i < std::size(record.m_zones) && record.m_zones[i]; ++i)
      {
        auto const other = TimeZone::Parse(record.m_zones[i]);
        ASSERT(other, (record.m_mwmName));
        if (other)
          mwmZones.m_other[otherCount++] = other;
      }
      zones.emplace(record.m_mwmName, mwmZones);
    }
    return zones;
  }();

  auto const it = kZones.find(mwmName);
  return it == kZones.end() ? nullptr : &it->second;
}

int32_t GetDeviceUtcOffset(time_t utc)
{
  std::tm local{};
  localtime_r(&utc, &local);
  int64_t const localSeconds = DaysFromCivil(local.tm_year + 1900, local.tm_mon + 1, local.tm_mday) * kSecondsInDay +
                               local.tm_hour * 3600 + local.tm_min * 60 + local.tm_sec;
  return static_cast<int32_t>(localSeconds - static_cast<int64_t>(utc));
}
}  // namespace routing
