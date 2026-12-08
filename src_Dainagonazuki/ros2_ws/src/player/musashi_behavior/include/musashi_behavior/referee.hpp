// Copyright 2026 Hibikino-Musashi
// SPDX-License-Identifier: Apache-2.0
//
// Referee command -> legacy Action, as communication.cpp did for the coach box.
// Commands are the MSL refbox names that musashi_rqt_refereebox_client puts in
// RefereeCmd.command; `own` says whether RefereeCmd.target_team is our team.
#pragma once

#include <algorithm>
#include <cctype>
#include <optional>
#include <string>

#include "musashi_behavior/world_model.hpp"

namespace musashi_behavior
{

inline std::string upper(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {return std::toupper(c);});
  return s;
}

// Returns the new action, or nullopt when the command does not change it
// (WELCOME, FIRST_HALF, ...). Position actions turn into Run actions on START
// inside Behavior::choice(), exactly as before.
inline std::optional<int> referee_to_action(const std::string & command, bool own)
{
  const std::string c = upper(command);
  if (c == "START") {return Action::Start;}
  if (c == "STOP" || c == "HALT" || c == "END_PART" || c == "END_GAME" || c == "PARK") {
    return Action::Stop;
  }
  if (c == "DROP_BALL" || c == "DROPBALL") {return Action::DropBall;}
  if (c == "KICKOFF") {return own ? Action::Position::MyKickOff : Action::Position::OppKickOff;}
  if (c == "FREEKICK") {return own ? Action::Position::MyFreeKick : Action::Position::OppFreeKick;}
  if (c == "GOALKICK") {return own ? Action::Position::MyGoalKick : Action::Position::OppGoalKick;}
  if (c == "THROWIN") {return own ? Action::Position::MyThrowIn : Action::Position::OppThrowIn;}
  if (c == "CORNER") {return own ? Action::Position::MyCornerKick : Action::Position::OppCornerKick;}
  if (c == "PENALTY") {
    return own ? Action::Position::MyPenaltyKick : Action::Position::OppPenaltyKick;
  }
  if (c == "GOAL") {return own ? Action::MyGoal : Action::OppGoal;}
  return std::nullopt;
}

}  // namespace musashi_behavior
