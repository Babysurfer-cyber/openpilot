#include <cassert>
#include "selfdrive/ui/safe_forward_traffic.h"

int main() {
  using safe_forward_traffic::evaluate;

  const auto normal = evaluate(1200, 500, {{0, 600, 1}, {600, 400, 2}, {1000, 200, 3}});
  assert(normal.valid && normal.ahead_m == 500);
  assert(normal.sections.size() == 2);
  assert(normal.sections[0].start_m == 0 && normal.sections[0].length_m == 100);
  assert(normal.sections[1].start_m == 100 && normal.sections[1].length_m == 400);

  // A shorter (but >=300m) reported span is displayed without inventing
  // another 200m of road or changing any cruise control.
  const auto short_span = evaluate(1200, 500, {{0, 800, 1}});
  assert(short_span.valid && short_span.ahead_m == 300);

  assert(!evaluate(1200, 500, {{0, 450, 1}, {550, 650, 2}}).valid); // unknown gap
  assert(!evaluate(1200, 500, {{0, 600, 0}, {600, 600, 0}}).valid); // unknown flow
  assert(!evaluate(1200, 950, {{0, 1200, 1}}).valid); // too little road ahead
  assert(!evaluate(1200, 500, {{0, 900, 1}, {800, 400, 2}}).valid); // overlap
  assert(!evaluate(1200, 500, {{0, 1200, 9}}).valid); // invalid code
  assert(!evaluate(1200, 500, {}).valid);
}
