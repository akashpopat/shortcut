#pragma once

#include "opening_hours.hpp"

#include <ctime>

namespace osmoh
{

/// Evaluates rules in the time zone of the process (localtime_r).
RuleState GetState(TRuleSequences const & rules, time_t const dateTime);

/// Evaluates rules in the local time that |toLocalTime| returns for a timestamp, i.e. in a time zone
/// of the caller's choice. Does not read the time zone of the process.
RuleState GetState(TRuleSequences const & rules, time_t const dateTime, TLocalTimeFn const & toLocalTime);

time_t GetNextTimeState(TRuleSequences const & rules, time_t const dateTime, RuleState state);

inline bool IsOpen(TRuleSequences const & rules, time_t const dateTime)
{
  return GetState(rules, dateTime) == RuleState::Open;
}

inline time_t GetNextTimeOpen(TRuleSequences const & rules, time_t const dateTime)
{
  if (GetState(rules, dateTime) == RuleState::Open)
    return dateTime;
  return GetNextTimeState(rules, dateTime, RuleState::Open);
}

inline bool IsClosed(TRuleSequences const & rules, time_t const dateTime)
{
  return GetState(rules, dateTime) == RuleState::Closed;
}

inline time_t GetNextTimeClosed(TRuleSequences const & rules, time_t const dateTime)
{
  if (GetState(rules, dateTime) == RuleState::Closed)
    return dateTime;
  return GetNextTimeState(rules, dateTime, RuleState::Closed);
}

inline bool IsUnknown(TRuleSequences const & rules, time_t const dateTime)
{
  return GetState(rules, dateTime) == RuleState::Unknown;
}

} // namespace osmoh
