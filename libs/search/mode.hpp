#pragma once

#include <string>

namespace search
{
enum class Mode
{
  Everywhere,
  Viewport,
  Downloader,
  Bookmarks,
  // Shortcut: POIs of given types along the remaining route, see along_route.hpp.
  AlongRoute,
  Count
};

std::string DebugPrint(Mode mode);
}  // namespace search
