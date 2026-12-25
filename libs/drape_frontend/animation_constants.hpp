#pragma once

namespace df
{
double constexpr kMaxAnimationTimeSec = 1.5;  // in seconds
// Time budget for the move phase of long-distance "pretty" move/follow animations (zoom out, move, zoom in).
// Each zoom phase gets half of it, so the whole animation takes at most twice this value.
double constexpr kMaxPrettyAnimationTimeSec = 0.75;  // in seconds

}  // namespace df
