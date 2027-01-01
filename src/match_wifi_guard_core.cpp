// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#include "thornbots_pkg/match_wifi_guard_core.hpp"
#include <sys/stat.h>
#include <unistd.h>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace thornbots_pkg {
bool MatchWifiGuard::observe(unsigned stage) {
  if (fired_) { return false; }
  consecutive_ = stage == 4 ? consecutive_ + 1 : 0;
  if (consecutive_ < 3) { return false; }
  fired_ = true;
  return true;
}
bool write_wifi_off_request(const std::string &path, std::string &error) {
  std::string temporary = path + ".XXXXXX";
  const int fd = mkstemp(temporary.data());
  if (fd < 0) { error = std::strerror(errno); return false; }
  constexpr char contents[] = "MATCH_BATTLE_WIFI_OFF\n";
  bool ok = fchmod(fd, 0600) == 0;
  std::size_t offset = 0;
  while (ok && offset < sizeof(contents) - 1) {
    const auto count = write(fd, contents + offset, sizeof(contents) - 1 - offset);
    if (count < 0 && errno == EINTR) { continue; }
    if (count <= 0) { ok = false; break; }
    offset += count;
  }
  if (ok) { ok = fsync(fd) == 0; }
  if (close(fd) != 0) { ok = false; }
  if (ok) { ok = rename(temporary.c_str(), path.c_str()) == 0; }
  if (!ok) {
    error = std::strerror(errno);
    unlink(temporary.c_str());
  }
  return ok;
}
}
