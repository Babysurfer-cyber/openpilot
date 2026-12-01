#pragma once

// Display-only SafeGuiding preview; never feed longitudinal, cruise or ATC control.
#include <algorithm>
#include <vector>

namespace safe_forward_traffic {
constexpr int PREVIEW_M = 500;
constexpr int MIN_VALID_AHEAD_M = 300;
constexpr int MAX_SOURCE_M = 2000000;
constexpr int MAX_SECTIONS = 128;

struct Section { int start_m; int length_m; int code; };
struct Snapshot {
  bool valid = false;
  int ahead_m = 0;
  std::vector<Section> sections;
};

inline Snapshot evaluate(int total_m, int progress_m, const std::vector<Section>& raw) {
  Snapshot result;
  if (total_m <= 0 || total_m > MAX_SOURCE_M || progress_m < 0 || progress_m >= total_m ||
      total_m - progress_m < MIN_VALID_AHEAD_M || raw.empty() || raw.size() > MAX_SECTIONS) return result;
  const int end_m = progress_m + std::min(PREVIEW_M, total_m - progress_m);
  int previous_end = 0;
  int covered_end = progress_m;
  bool has_known_congestion = false;
  for (const auto &section : raw) {
    if (section.start_m < previous_end || section.length_m <= 0 ||
        section.start_m > total_m || section.length_m > total_m - section.start_m ||
        section.code < 0 || section.code > 3) return {};
    const int section_end = section.start_m + section.length_m;
    previous_end = section_end;
    if (section_end <= progress_m || section.start_m >= end_m) continue;
    const int begin = std::max(section.start_m, progress_m);
    const int end = std::min(section_end, end_m);
    if (begin > covered_end) return {};
    covered_end = std::max(covered_end, end);
    result.sections.push_back({begin - progress_m, end - begin, section.code});
    has_known_congestion |= section.code != 0;
  }
  // Display 300-500m of verified forward data; never extend the bar into unreported road.
  if (covered_end - progress_m < MIN_VALID_AHEAD_M || !has_known_congestion) return {};
  result.valid = true;
  result.ahead_m = covered_end - progress_m;
  return result;
}
}  // namespace safe_forward_traffic
