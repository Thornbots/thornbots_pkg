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
#include <gtest/gtest.h>
#include <sys/stat.h>
#include <unistd.h>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

TEST(MatchWifiGuard, ConsecutiveBattleAndOneShot) {
  thornbots_pkg::MatchWifiGuard guard;
  EXPECT_FALSE(guard.observe(4));
  EXPECT_FALSE(guard.observe(4));
  EXPECT_FALSE(guard.observe(3));
  EXPECT_FALSE(guard.observe(4));
  EXPECT_FALSE(guard.observe(4));
  EXPECT_TRUE(guard.observe(4));
  for (unsigned stage : {4, 5, 0, 4, 4, 4}) { EXPECT_FALSE(guard.observe(stage)); }
}
TEST(MatchWifiGuard, AtomicFixedRequestAndMissingDirectory) {
  char directory[] = "/tmp/match-wifi-core-XXXXXX";
  ASSERT_NE(mkdtemp(directory), nullptr);
  const std::filesystem::path root(directory), request = root / "wifi-off.request";
  std::string error;
  EXPECT_FALSE(thornbots_pkg::write_wifi_off_request((root / "missing/request").string(), error));
  EXPECT_FALSE(std::filesystem::exists(root / "missing"));
  EXPECT_FALSE(error.empty());
  ASSERT_TRUE(thornbots_pkg::write_wifi_off_request(request.string(), error));
  struct stat info {};
  ASSERT_EQ(stat(request.c_str(), &info), 0);
  EXPECT_EQ(info.st_mode & 07777, 0600);
  EXPECT_EQ(info.st_nlink, 1U);
  std::ifstream input(request);
  const std::string contents((std::istreambuf_iterator<char>(input)), {});
  EXPECT_EQ(contents, "MATCH_BATTLE_WIFI_OFF\n");
  EXPECT_EQ(std::distance(std::filesystem::directory_iterator(root),
    std::filesystem::directory_iterator()), 1);
  EXPECT_FALSE(thornbots_pkg::write_wifi_off_request(root.string(), error));
  EXPECT_EQ(std::distance(std::filesystem::directory_iterator(root),
    std::filesystem::directory_iterator()), 1);
  std::filesystem::remove_all(root);
}
