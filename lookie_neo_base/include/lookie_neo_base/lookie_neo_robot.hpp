#ifndef LOOKIE_NEO_ROBOT_HPP
#define LOOKIE_NEO_ROBOT_HPP

// Keep the existing SDK API unchanged; expose its robot under the local name.
#include "ugv_sdk/mobile_robot/tracer_robot.hpp"

namespace westonrobot {
using LookieNeoRobot = TracerRobot;
}  // namespace westonrobot

#endif  // LOOKIE_NEO_ROBOT_HPP
