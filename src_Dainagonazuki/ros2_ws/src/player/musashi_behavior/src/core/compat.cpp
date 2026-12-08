// Copyright 2026 Hibikino-Musashi
// SPDX-License-Identifier: Apache-2.0
//
// Pieces of the legacy behavior that are not part of the game logic.
//  - printf sink for the debug output of the ported code
//  - demo / remote-control / calibration modes, which were driven from the
//    keyboard or a Wii remote on the robot PC. They are out of scope for the
//    ROS 2 port, so the robot simply stops if one of those actions arrives.
#include <cstdarg>
#include <cstdio>

#include "./behavior.h"

namespace musashi_behavior
{

bool & behavior_printf_enabled()
{
  static bool enabled = false;
  return enabled;
}

int behavior_printf(const char * fmt, ...)
{
  if (!behavior_printf_enabled()) {return 0;}
  va_list args;
  va_start(args, fmt);
  const int n = std::vfprintf(stdout, fmt, args);
  va_end(args);
  return n;
}

void Behavior::runPassPractice(Data &) {stop();}
void Behavior::posPassPractice(Data &) {stop();}
void Behavior::runDemo(Data &) {stop();}
void Behavior::posDemo(Data &) {stop();}
void Behavior::runGameFuroOffence(Data &) {stop();}
void Behavior::posGameFuroOffence(Data &) {stop();}
void Behavior::runGameFuroDefence(Data &) {stop();}
void Behavior::posGameFuroDefence(Data &) {stop();}
void Behavior::remote(Data &) {stop();}
void Behavior::calibCompass(Data &) {stop();}

}  // namespace musashi_behavior
