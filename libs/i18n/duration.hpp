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

/// \brief Hours + minutes only, seconds dropped. Mirrors Android's Utils.formatRoutingTime style:
/// "<m> min" for sub-hour durations, "<h> h <m> min" otherwise. Used for compact ETA labels
/// (e.g. balloons on route variants); reuse from C++ when you'd otherwise round-trip through JNI.
std::string GetHoursMinutesString(Duration const & duration);
}  // namespace platform
