#include "storage/storage_tests/test_map_files_downloader.hpp"

namespace storage
{
TestMapFilesDownloader::TestMapFilesDownloader() : HttpMapFilesDownloader()
{
  SetServersList({"http://localhost:34568/unit_tests/"});
}

void TestMapFilesDownloader::DownloadAsStringFromMeta(std::string /* url */,
                                                      std::function<bool(std::string const &)> && callback,
                                                      bool /* forceReset */)
{
  callback(std::string());
}
}  // namespace storage
