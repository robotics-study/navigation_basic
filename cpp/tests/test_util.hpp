#pragma once

#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "navigation/maps/occupancy_grid.hpp"

namespace navigation::test {

// Builds a grid from an ASCII layout: '.' = free, '#' = occupied. rows[0] is the
// top image row. resolution 0.5, origin (0,0) — enough for geometry/search tests.
inline maps::OccupancyGrid2D make_grid(const std::vector<std::string>& rows, int connectivity = 8,
                                       unsigned seed = 0) {
  int h = static_cast<int>(rows.size());
  int w = static_cast<int>(rows.empty() ? 0 : rows[0].size());
  std::vector<bool> free_cells(static_cast<size_t>(h) * w);
  for (int r = 0; r < h; ++r) {
    for (int c = 0; c < w; ++c) free_cells[static_cast<size_t>(r) * w + c] = rows[r][c] == '.';
  }
  return maps::OccupancyGrid2D(h, w, 0.5, 0.0, 0.0, std::move(free_cells), connectivity, seed);
}

// Writes content to a unique temp file and returns its path (auto-cleaned by the
// OS temp dir). ctest runs every test in its own process, so the counter alone would let
// parallel tests overwrite each other's file. Used to exercise loaders/validators against real file contents.
inline std::string write_temp(const std::string& name, const std::string& content) {
  static std::atomic<int> counter{0};
  std::filesystem::path dir = std::filesystem::temp_directory_path() / "navigation_tests";
  std::filesystem::create_directories(dir);
  std::filesystem::path p = dir / (std::to_string(getpid()) + "_" + std::to_string(counter++) + "_" + name);
  std::ofstream(p) << content;
  return p.string();
}

// Length of the shortest path announced by any path_found event of a JSONL trace;
// infinity when there is none.
inline double best_reported_cost(const std::string& trace) {
  double best = std::numeric_limits<double>::infinity();
  std::istringstream in(trace);
  for (std::string line; std::getline(in, line);) {
    if (line.find("\"event\":\"path_found\"") == std::string::npos) continue;
    std::vector<double> xy;
    const char* p = line.c_str() + line.find("\"path\":[");
    while (*p != '\0') {
      char* end = nullptr;
      double v = std::strtod(p, &end);
      if (end == p) {
        ++p;
        continue;
      }
      xy.push_back(v);
      p = end;
    }
    double cost = 0.0;
    for (size_t i = 3; i < xy.size(); i += 2) {
      cost += std::hypot(xy[i - 1] - xy[i - 3], xy[i] - xy[i - 2]);
    }
    best = std::min(best, cost);
  }
  return best;
}

inline std::string repo_path(const std::string& rel) {
  return std::string(NAVIGATION_REPO_DIR) + "/" + rel;
}

}  // namespace navigation::test
