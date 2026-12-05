#include <assert.h>
#include <stdio.h>
#include "ev6_piggyback_model.h"

static const ModelEvidence good = {true, true, true, true, true, true, true};

static void test_single_observation(void) {
  PiggybackModel m = {0};
  assert(model_arm(&m, 1, 100, good));
  assert(model_observe(&m, 110, 50, good));
  assert(m.state == MODEL_OBSERVED);
  assert(!model_observe(&m, 111, 50, good));
  assert(!model_arm(&m, 1, 112, good));
  assert(model_arm(&m, 2, 113, good));
  model_cancel(&m);
  assert(!model_observe(&m, 114, 50, good));
}

static void test_faults(void) {
  ModelEvidence bad[] = {
    {false,true,true,true,true,true,true},
    {true,false,true,true,true,true,true},
    {true,true,false,true,true,true,true},
    {true,true,true,false,true,true,true},
    {true,true,true,true,false,true,true},
    {true,true,true,true,true,false,true},
    {true,true,true,true,true,true,false}
  };
  for (unsigned i = 0; i < sizeof(bad)/sizeof(bad[0]); ++i) {
    PiggybackModel m = {0};
    assert(!model_arm(&m, 1, 100, bad[i]));
    assert(!model_arm(&m, 1, 101, good));
    assert(model_arm(&m, 2, 102, good));
    assert(!model_observe(&m, 103, 50, bad[i]));
    assert(!model_observe(&m, 104, 50, good));
    assert(m.state == MODEL_STOPPED);
  }
}

static void test_timeout(void) {
  PiggybackModel m = {0};
  assert(model_arm(&m, 1, 100, good));
  assert(!model_observe(&m, 150, 50, good));
  assert(model_arm(&m, 2, UINT32_MAX - 10U, good));
  assert(model_observe(&m, 5, 50, good));
  assert(model_arm(&m, 3, 100, good));
  assert(!model_observe(&m, 99, 50, good));
  assert(model_arm(&m, 4, 100, good));
  assert(!model_observe(&m, 101, 0, good));
}

static void test_overlap(void) {
  PiggybackModel m = {0};
  assert(model_arm(&m, 1, 100, good));
  assert(!model_arm(&m, 2, 101, good));
  assert(!model_observe(&m, 102, 50, good));
  assert(!model_arm(&m, 2, 103, good));
}

int main(void) {
  test_single_observation();
  test_faults();
  test_timeout();
  test_overlap();
  puts("PASS: 4 groups (including 7 fault inputs)");
  return 0;
}
