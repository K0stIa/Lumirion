// Belt-drive open-loop variant ([env:teensy40_belt5]) on the simulated rig.
#define HEAD_POLE_PAIRS 7
#define HEAD_GEAR_RATIO 5.0
#define HEAD_OPEN_LOOP 1
#define HEAD_SUPPLY_V 11.1f
#define HEAD_VOLTAGE_LIMIT 9.0f

#include "../sim/head_sim_tests.h"

int main(int, char**) {
  UNITY_BEGIN();
  RUN_SHARED_HEAD_SIM_TESTS();
  return UNITY_END();
}
