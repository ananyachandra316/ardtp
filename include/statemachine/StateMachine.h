#pragma once
#include <string>

// All possible robot states
enum class RobotState
{
    Idle,
    Navigate,
    AvoidObstacle,
    Replan,
    TargetReached
};

// Converts state to a readable string for the debug dashboard
inline std::string stateToString(RobotState state)
{
    switch (state)
    {
        case RobotState::Idle:          return "Idle";
        case RobotState::Navigate:      return "Navigate";
        case RobotState::AvoidObstacle: return "AvoidObstacle";
        case RobotState::Replan:        return "Replan";
        case RobotState::TargetReached: return "TargetReached";
        default:                        return "Unknown";
    }
}