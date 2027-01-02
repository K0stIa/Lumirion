// The SimpleFOC translation units the simulation needs, pulled into the test
// program (the native environment does not build the library itself).
#pragma once

#include "BLDCMotor.cpp"
#include "common/base_classes/CurrentSense.cpp"
#include "common/base_classes/FOCMotor.cpp"
#include "common/base_classes/Sensor.cpp"
#include "common/foc_utils.cpp"
#include "common/lowpass_filter.cpp"
#include "common/pid.cpp"
#include "common/time_utils.cpp"
