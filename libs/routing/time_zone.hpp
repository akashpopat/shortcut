#pragma once

#include <cstdint>
#include <ctime>
#include <optional>
#include <string_view>

namespace routing
{
/// Rules of a time zone in the POSIX TZ format, like "CET-1CEST,M3.5.0,M10.5.0/3" or "<+0530>-5:30":
/// UTC offset of the standard time and, if the zone has a daylight saving time, its offset and the
/// rules of two yearly transitions.
/// Works without a time zone database and without the process time zone (TZ), so it can be used
/// from any thread. Knows only the current rules of a zone, not its history.
class TimeZone
{
public:
  /// @return nullopt if |posixTz| is not a valid POSIX TZ string or has a DST without transition rules.
  static std::optional<TimeZone> Parse(std::string_view posixTz);

  /// @return Seconds to add to UTC to get local time at the moment |utc| (positive to the east).
  int32_t GetUtcOffset(time_t utc) const;

  /// Thread safe analog of localtime_r() for this zone. Fills all fields except tm_zone.
  std::tm ToLocalTime(time_t utc) const;

  bool operator==(TimeZone const & rhs) const;

private:
  /// A moment of year when the DST starts or ends.
  struct Transition
  {
    enum class Type : uint8_t
    {
      MonthWeekDay,  // Mm.w.d: day d (0 is Sunday) of week w (5 is the last one) of month m.
      JulianNoLeap,  // Jn: day 1..365 of year, February 29 is never counted.
      ZeroBasedDay   // n: day 0..365 of year, February 29 is counted in leap years.
    };

    /// @return Seconds from the beginning of |year| in local wall clock time.
    int64_t GetSecondsFromYearStart(int year) const;

    bool operator==(Transition const & rhs) const;

    Type m_type = Type::MonthWeekDay;
    uint8_t m_month = 0;           // 1..12, MonthWeekDay only.
    uint8_t m_week = 0;            // 1..5, MonthWeekDay only.
    uint16_t m_day = 0;            // Day of week for MonthWeekDay, day of year otherwise.
    int32_t m_time = 2 * 60 * 60;  // Seconds from the midnight, can be negative or more than a day.
  };

  static bool ParseTransition(std::string_view & s, Transition & transition);

  int32_t m_stdOffset = 0;
  int32_t m_dstOffset = 0;
  bool m_hasDst = false;
  Transition m_dstStart;
  Transition m_dstEnd;
};

/// Time zones of an mwm region, see mwm_time_zones.inc.
struct MwmTimeZones
{
  /// Zone which covers the largest part of the region.
  TimeZone m_main;
  /// Zone of some other part if the region is split between zones.
  std::optional<TimeZone> m_other[2];
};

/// @return Time zones of the region with the mwm (country file) name |mwmName|,
/// nullptr if the region is unknown. The result lives forever.
MwmTimeZones const * GetMwmTimeZones(std::string_view mwmName);

/// @return Seconds to add to UTC to get local time of the process time zone at the moment |utc|.
int32_t GetDeviceUtcOffset(time_t utc);
}  // namespace routing
