// Local stdin/stdout harness around the frozen EGO Window. No ROS or driver headers.
#include "outdoor_lidar.h"
#include <chrono>
#include <cstdio>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

using outdoor_lidar::Cell;
using outdoor_lidar::Window;
using outdoor_lidar::XYZ;

int main() {
#ifdef _WIN32
  if (_setmode(_fileno(stdin), _O_BINARY) == -1 || _setmode(_fileno(stdout), _O_BINARY) == -1)
    return 1;
#endif
  Window before, next;
  for (;;) {
    std::int32_t args[10];
    const auto bytes = std::fread(args, 1, sizeof(args), stdin);
    if (!bytes && std::feof(stdin)) return 0;
    if (bytes != sizeof(args)) return 2;
    const Cell lo{{args[0], args[1], args[2]}}, hi{{args[3], args[4], args[5]}};
    const int radius = args[6], ceiling = args[7], fresh = args[8], count = args[9];
    if (count <= 0 || count > 65536 || radius < 0 || (fresh != 0 && fresh != 1)) return 3;
    std::size_t cells = 1;
    for (int d = 0; d < 3; ++d) {
      if (lo[d] < 0 || hi[d] < lo[d] || hi[d] >= INT32_MAX - radius) return 4;
      const auto extent = hi[d] - lo[d] + 1;
      if (cells > 4194304u / extent) return 4;
      cells *= extent;
    }
    using Row = std::array<double, 8>;
    static_assert(sizeof(Row) == sizeof(double) * 8, "unexpected padding");
    std::vector<Row> rows(count);
    if (std::fread(rows.data(), sizeof(Row), rows.size(), stdin) != rows.size()) return 5;
    for (const Row& row : rows) {
      for (auto value : row) if (!std::isfinite(value)) return 6;
      const XYZ sensor{{row[0], row[1], row[2]}}, ray{{row[3], row[4], row[5]}};
      const double limit = row[6];
      const bool hit = row[7] == 1.;
      if (limit <= 0. || limit > 1. || (hit && limit != 1.) || (!hit && row[7] != 0.)) return 7;
      for (int d = 0; d < 3; ++d) {
        if (sensor[d] < lo[d] || sensor[d] >= hi[d]+1. ||
            (hit && std::abs(sensor[d]+ray[d]) >= INT32_MAX)) return 8;
      }
    }
    const auto started = std::chrono::steady_clock::now();
    next.begin(lo, hi);
    for (const Row& row : rows) {
      next.trace({{row[0], row[1], row[2]}}, {{row[3], row[4], row[5]}}, row[6], row[7] == 1.);
    }
    if (!next.observed()) {
      if (std::putchar(0) == EOF || std::fflush(stdout)) return 9;
      continue;
    }
    next.finish(before, radius, ceiling, fresh);
    const std::uint64_t nanos = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now()-started).count();
    std::vector<std::uint8_t> codes;
    codes.reserve(cells);
    for (int x = lo[0]; x <= hi[0]; ++x)
      for (int y = lo[1]; y <= hi[1]; ++y)
        for (int z = lo[2]; z <= hi[2]; ++z) {
          const Cell p{{x, y, z}};
          codes.push_back(next.evidence(p) | (next.inflated(p) ? 8 : 0));
        }
    if (std::putchar(1) == EOF || std::fwrite(&nanos, sizeof(nanos), 1, stdout) != 1 ||
        std::fwrite(codes.data(), 1, cells, stdout) != cells ||
        std::fflush(stdout)) return 10;
    std::swap(before, next);
  }
}
