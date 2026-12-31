#pragma once

#include "3party/opening_hours/opening_hours.hpp"

#include <cstdint>
#include <ctime>
#include <optional>
#include <string>

namespace platform::tests_support
{
using Month = osmoh::MonthDay::Month;
using Weekday = osmoh::Weekday;

/// Times are local times of the process time zone (TZ), see ScopedTimeZone.
time_t GetUnixtimeByDate(uint16_t year, Month month, uint8_t monthDay, uint8_t hours, uint8_t minutes);
time_t GetUnixtimeByWeekday(uint16_t year, Month month, Weekday weekday, uint8_t hours, uint8_t minutes);

/// Sets the process time zone (TZ) for a scope, like "Europe/Moscow", and restores the previous one afterwards.
/// Changes the environment: not for a scope where other threads read the time zone.
class ScopedTimeZone
{
public:
  explicit ScopedTimeZone(char const * tz);
  ~ScopedTimeZone();

  ScopedTimeZone(ScopedTimeZone const &) = delete;
  ScopedTimeZone & operator=(ScopedTimeZone const &) = delete;

private:
  std::optional<std::string> m_oldTz;
};
}  // namespace platform::tests_support
