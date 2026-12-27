/*******************************************************************************
 The MIT License (MIT)

 Copyright (c) 2014 Alexander Borsuk <me@alex.bio> from Minsk, Belarus

 Permission is hereby granted, free of charge, to any person obtaining a copy
 of this software and associated documentation files (the "Software"), to deal
 in the Software without restriction, including without limitation the rights
 to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 copies of the Software, and to permit persons to whom the Software is
 furnished to do so, subject to the following conditions:

 The above copyright notice and this permission notice shall be included in all
 copies or substantial portions of the Software.

 THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 SOFTWARE.
 *******************************************************************************/
#include "platform/http_client.hpp"
#include "platform/platform.hpp"

#include "coding/zlib.hpp"

#include "base/assert.hpp"
#include "base/exception.hpp"
#include "base/logging.hpp"
#include "base/macros.hpp"
#include "base/string_utils.hpp"

#include <boost/uuid/uuid_generators.hpp>
#include <boost/uuid/uuid_io.hpp>

#include <array>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <cstdio>  // popen, tmpnam

#ifdef _MSC_VER
#define popen  _popen
#define pclose _pclose
#else
#include <fcntl.h>     // O_CLOEXEC, fcntl
#include <spawn.h>     // posix_spawnp
#include <sys/wait.h>  // waitpid
#include <unistd.h>    // close, pipe

#include <cerrno>

extern char ** environ;
#endif

using namespace coding;

namespace
{
DECLARE_EXCEPTION(PipeCallError, RootException);

struct ScopedRemoveFile
{
  ScopedRemoveFile() = default;
  explicit ScopedRemoveFile(std::string const & fileName) : m_fileName(fileName) {}

  ~ScopedRemoveFile()
  {
    if (!m_fileName.empty())
      std::remove(m_fileName.c_str());
  }

  std::string m_fileName;
};

static std::string ReadFileAsString(std::string const & filePath)
{
  std::ifstream ifs(filePath, std::ifstream::in);
  if (!ifs.is_open())
    return {};

  return {std::istreambuf_iterator<char>(ifs), std::istreambuf_iterator<char>()};
}

// Shortcut: runs curl with |args| (without the program name) and returns its standard output. Except on Windows,
// curl is started directly, without a shell, so a URL, header or cookie can't be interpreted by a shell.
std::string RunCurl(std::vector<std::string> const & args)
{
#ifdef _MSC_VER
  std::string cmd = "curl";
  for (auto const & arg : args)
  {
    cmd += " \"";
    for (char const c : arg)
    {
      if (c == '"')
        cmd += '\\';
      cmd += c;
    }
    cmd += '"';
  }

  FILE * pipe = ::popen(cmd.c_str(), "r");
  ASSERT(pipe, ());
  std::array<char, 8 * 1024> arr;
  std::string result;
  size_t read;
  do
  {
    read = ::fread(arr.data(), 1, arr.size(), pipe);
    if (read > 0)
      result.append(arr.data(), read);
  }
  while (read == arr.size());

  auto const err = ::pclose(pipe);
  // Exception will be cought in RunHTTPRequest
  if (err)
    throw PipeCallError("", "Error " + strings::to_string(err) + " while calling " + cmd);

  return result;
#else
  std::vector<char *> argv;
  argv.reserve(args.size() + 2);
  argv.push_back(const_cast<char *>("curl"));
  for (auto const & arg : args)
    argv.push_back(const_cast<char *>(arg.c_str()));
  argv.push_back(nullptr);

  // Close-on-exec, so curl processes started concurrently from other threads don't inherit this pipe's write end
  // (which would keep it open, and our read() blocked, until they exit). The child's stdout is a dup2() copy.
  int fds[2];
#ifdef __linux__
  if (::pipe2(fds, O_CLOEXEC) != 0)
    throw PipeCallError("", "Can't create a pipe for curl");
#else
  if (::pipe(fds) != 0)
    throw PipeCallError("", "Can't create a pipe for curl");
  ::fcntl(fds[0], F_SETFD, FD_CLOEXEC);
  ::fcntl(fds[1], F_SETFD, FD_CLOEXEC);
#endif

  posix_spawn_file_actions_t actions;
  posix_spawn_file_actions_init(&actions);
  posix_spawn_file_actions_adddup2(&actions, fds[1], STDOUT_FILENO);
  posix_spawn_file_actions_addclose(&actions, fds[0]);
  posix_spawn_file_actions_addclose(&actions, fds[1]);

  pid_t pid;
  int const spawnErr = ::posix_spawnp(&pid, "curl", &actions, nullptr, argv.data(), environ);
  posix_spawn_file_actions_destroy(&actions);
  ::close(fds[1]);
  if (spawnErr != 0)
  {
    ::close(fds[0]);
    throw PipeCallError("", "Error " + strings::to_string(spawnErr) + " while starting curl");
  }

  std::array<char, 8 * 1024> arr;
  std::string result;
  while (true)
  {
    ssize_t const read = ::read(fds[0], arr.data(), arr.size());
    if (read == 0)
      break;
    if (read < 0)
    {
      if (errno == EINTR)
        continue;
      break;
    }
    result.append(arr.data(), static_cast<size_t>(read));
  }
  ::close(fds[0]);

  int status = 0;
  while (::waitpid(pid, &status, 0) < 0 && errno == EINTR)
  {}
  // Exception will be cought in RunHTTPRequest
  if (!WIFEXITED(status) || WEXITSTATUS(status) != 0)
    throw PipeCallError("", "Error " + strings::to_string(status) + " while calling curl for " + args.back());

  return result;
#endif
}

std::string GetTmpFileName()
{
  boost::uuids::random_generator gen;
  boost::uuids::uuid u = gen();

  std::stringstream ss;
  ss << u;

  ASSERT(!ss.str().empty(), ());

  return GetPlatform().TmpPathForFile(ss.str());
}

using HeadersVector = std::vector<std::pair<std::string, std::string>>;

HeadersVector ParseHeaders(std::string const & raw)
{
  std::istringstream stream(raw);
  HeadersVector headers;
  std::string line;
  while (getline(stream, line))
  {
    auto const cr = line.rfind('\r');
    if (cr != std::string::npos)
      line.erase(cr);

    auto const delims = line.find(": ");
    if (delims != std::string::npos)
      headers.emplace_back(line.substr(0, delims), line.substr(delims + 2));
  }
  return headers;
}

bool WriteToFile(std::string const & fileName, std::string const & data)
{
  std::ofstream ofs(fileName);
  if (!ofs.is_open())
  {
    LOG(LERROR, ("Failed to write into a temporary file."));
    return false;
  }

  ofs << data;
  return true;
}

std::string Decompress(std::string const & compressed, std::string const & encoding)
{
  std::string decompressed;

  if (encoding == "deflate")
  {
    ZLib::Inflate inflate(ZLib::Inflate::Format::ZLib);

    // We do not check return value of inflate here.
    // It may return false if compressed data is broken or if there is some unconsumed data
    // at the end of buffer. The second case considered as ok by some http clients.
    // For example, server we use for AsyncGuiThread_GetHotelInfo test adds '\n' to the end of the buffer
    // and MacOS client and some versions of curl return no error.
    UNUSED_VALUE(inflate(compressed, back_inserter(decompressed)));
  }
  else
  {
    ASSERT(false, ("Unsupported Content-Encoding:", encoding));
  }

  return decompressed;
}
}  // namespace
// Used as a test stub for basic HTTP client implementation.
// Make sure that you have curl installed in the PATH.
// TODO(AlexZ): Not a production-ready implementation.
namespace platform
{
// Extract HTTP headers via temporary file with -D switch.
// HTTP status code is extracted from curl output (-w switches).
// Redirects are handled recursively. TODO(AlexZ): avoid infinite redirects loop.
bool HttpClient::RunHttpRequest()
{
  ScopedRemoveFile headers_deleter(GetTmpFileName());
  ScopedRemoveFile body_deleter;
  ScopedRemoveFile received_file_deleter;

  std::vector<std::string> args = {"-s", "-w", "%{http_code}", "-D", headers_deleter.m_fileName};
  // From curl manual:
  // This  option [-X] only changes the actual word used in the HTTP request, it does not alter
  // the way curl behaves. So for example if you want to make a proper
  // HEAD request, using -X HEAD will not suffice. You need to use the -I, --head option.
  if (m_httpMethod == "HEAD")
    args.emplace_back("-I");
  else
    args.insert(args.end(), {"-X", m_httpMethod});

  for (auto const & header : m_headers)
    args.insert(args.end(), {"-H", header.first + ": " + header.second});

  if (!m_cookies.empty())
    args.insert(args.end(), {"-b", m_cookies});

  args.insert(args.end(), {"-m", strings::to_string(m_timeoutSec)});

  if (!m_bodyData.empty())
  {
    body_deleter.m_fileName = GetTmpFileName();
    // POST body through tmp file to avoid breaking command line.
    if (!WriteToFile(body_deleter.m_fileName, m_bodyData))
      return false;

    // TODO(AlexZ): Correctly clean up this internal var to avoid client confusion.
    m_inputFile = body_deleter.m_fileName;
  }
  // Content-Length is added automatically by curl.
  if (!m_inputFile.empty())
    args.insert(args.end(), {"--data-binary", "@" + m_inputFile});

  // Use temporary file to receive data from server.
  // If user has specified file name to save data, it is not temporary and is not deleted automatically.
  std::string rfile = m_outputFile;
  if (rfile.empty())
  {
    rfile = GetTmpFileName();
    received_file_deleter.m_fileName = rfile;
  }

  // "--" ends the options, so a URL starting with "-" can't be taken for one.
  args.insert(args.end(), {"-o", rfile, "--", m_urlRequested});

  LOG(LDEBUG, ("Executing curl", args));

  try
  {
    m_errorCode = stoi(RunCurl(args));
  }
  catch (RootException const & ex)
  {
    LOG(LERROR, (ex.Msg()));
    return false;
  }

  m_headers.clear();
  auto const headers = ParseHeaders(ReadFileAsString(headers_deleter.m_fileName));
  std::string serverCookies;
  std::string headerKey;
  for (auto const & header : headers)
  {
    if (strings::EqualNoCase(header.first, "Set-Cookie"))
    {
      serverCookies += header.second + ", ";
    }
    else
    {
      if (strings::EqualNoCase(header.first, "Location"))
        m_urlReceived = header.second;

      if (m_loadHeaders)
      {
        headerKey = header.first;
        strings::AsciiToLower(headerKey);
        m_headers.emplace(headerKey, header.second);
      }
    }
  }
  m_headers.emplace("Set-Cookie", NormalizeServerCookies(std::move(serverCookies)));

  if (m_urlReceived.empty())
  {
    m_urlReceived = m_urlRequested;
    // Load body contents in final request only (skip redirects).
    // Sometimes server can reply with empty body, and it's ok.
    if (m_outputFile.empty())
      m_serverResponse = ReadFileAsString(rfile);
  }
  else if (m_followRedirects)
  {
    // Follow HTTP redirect.
    // TODO(AlexZ): Should we check HTTP redirect code here?
    LOG(LDEBUG, ("HTTP redirect", m_errorCode, "to", m_urlReceived));

    HttpClient redirect(m_urlReceived);
    redirect.SetCookies(CombinedCookies());

    if (!redirect.RunHttpRequest())
    {
      m_errorCode = -1;
      return false;
    }

    m_errorCode = redirect.ErrorCode();
    m_urlReceived = redirect.UrlReceived();
    m_headers = std::move(redirect.m_headers);
    m_serverResponse = std::move(redirect.m_serverResponse);
  }

  for (auto const & header : headers)
  {
    if (strings::EqualNoCase(header.first, "content-encoding") && !strings::EqualNoCase(header.second, "identity"))
    {
      m_serverResponse = Decompress(m_serverResponse, header.second);
      LOG(LDEBUG, ("Response with", header.second, "is decompressed."));
      break;
    }
  }
  return true;
}
}  // namespace platform
