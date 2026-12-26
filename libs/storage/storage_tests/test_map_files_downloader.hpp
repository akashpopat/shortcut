#pragma once

#include "storage/http_map_files_downloader.hpp"

#include <functional>
#include <string>

namespace storage
{
// Downloads map files by HTTP from the local test server (tools/python/test_server).
class TestMapFilesDownloader : public HttpMapFilesDownloader
{
public:
  TestMapFilesDownloader();

  // Tests should not send requests to the real meta server: otherwise Storage switches to the maps version
  // which is published there, overwrites countries.txt and downloads maps from the real map servers.
  // Answers immediately like the server is unreachable, so Storage starts the pending downloads
  // for the current maps version.
  void DownloadAsStringFromMeta(std::string url, std::function<bool(std::string const &)> && callback,
                                bool forceReset = false) override;
};
}  // namespace storage
