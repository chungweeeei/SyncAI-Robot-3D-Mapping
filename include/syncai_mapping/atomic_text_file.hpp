#ifndef SYNCAI_MAPPING__ATOMIC_TEXT_FILE_HPP_
#define SYNCAI_MAPPING__ATOMIC_TEXT_FILE_HPP_

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <system_error>

namespace syncai_mapping
{

// `text` as `path`, through `tmp` (in the same directory) and a rename, so a reader never sees
// half a file. Throws std::runtime_error, `tmp` removed, naming the file but not its directory:
// the message may land in a sidecar, which holds no absolute path.
inline void writeTextAtomic(
  const std::filesystem::path & path, const std::filesystem::path & tmp, const std::string & text)
{
  auto fail = [&tmp](const std::string & what) {
    std::error_code ec;
    std::filesystem::remove(tmp, ec);
    throw std::runtime_error(what);
  };
  std::ofstream out(tmp, std::ios::trunc);
  out << text;
  out.close();
  if (!out) fail("cannot write " + path.filename().string());
  std::error_code ec;
  std::filesystem::rename(tmp, path, ec);
  if (ec) fail("cannot rename " + path.filename().string() + ": " + ec.message());
}

}  // namespace syncai_mapping

#endif  // SYNCAI_MAPPING__ATOMIC_TEXT_FILE_HPP_
