#include "system/camerad/cameras/camera_common.h"

#include <cassert>

#include "common/params.h"
#include "common/util.h"

int main(int argc, char *argv[]) {
  // Keep normal scheduling priority on an isolated core. Core 7 also runs
  // modeld/DM; validate frame delivery and inference latency under load.
  // Keep camera IRQ affinity in Tici.set_power_save in sync.
  int ret = util::set_core_affinity({7});
  assert(ret == 0 || Params().getBool("IsOffroad")); // failure ok while offroad due to offlining cores

  camerad_thread();
  return 0;
}
