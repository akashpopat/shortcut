#pragma once

#include "platform/duration.hpp"

#include <string>

namespace platform
{
struct Locale;

std::string GetUnitsString(Duration::Units unit);

std::string GetLocalizedString(Duration const & duration, std::initializer_list<Duration::Units> units,
                               Locale const & locale);
std::string GetPlatformLocalizedString(Duration const & duration);

/// \brief Hours + minutes only, seconds rounded to the nearest minute (+30 s, half-up). Format:
/// "<m> min" for sub-hour durations, "<h> h <m> min" otherwise; the trailing "0 min" is omitted
/// for whole-hour values. Used for compact ETA labels (e.g. balloons on route variants).
std::string GetHoursMinutesString(Duration const & duration);
}  // namespace platform
