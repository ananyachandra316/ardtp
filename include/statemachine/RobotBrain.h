#pragma once

#include "statemachine/StateMachine.h"
#include "planning/AStarPlanner.h"
#include "planning/Waypoint.h"
#include "perception/SensorArray.h"
#include "core/OccupancyGrid.h"
#include "robot/Robot.h"
#include <vector>

// RobotBrain owns the state machine logic.
// Every frame it looks at sensor data and robot status
// and decides what state the robot should be in.

class RobotBrain
{
public:
    RobotBrain();

    // Call every frame — updates state based on sensors and robot status
    void update(
        Robot&              robot,
        const SensorArray&  sensors,
        const OccupancyGrid& grid,
        float               dt
    );

    // Give the brain a new goal to navigate to
    void setGoal(Waypoint goal, Robot& robot, const OccupancyGrid& grid);

    // Current state — for debug display
    RobotState getState() const { return m_state; }

    // Has the robot reached its goal?
    bool isGoalReached() const { return m_state == RobotState::TargetReached; }

    bool justEnteredAvoid() const { return m_justEnteredAvoid; }
    int getCollisionCount() const { return m_collisionCount; }
    void resetCollisionCount() { m_collisionCount = 0; }
    

private:
    RobotState   m_state;
    Waypoint     m_goal;
    bool         m_hasGoal;
    AStarPlanner m_planner;

    float m_avoidTimer;      // how long we've been avoiding
    float m_replanTimer;     // cooldown before replanning again

    // Sensor threshold — if wall within this many pixels ahead, avoid
    static constexpr float OBSTACLE_THRESHOLD = 60.f;
    static constexpr float AVOID_DURATION     = 0.4f;

    void transitionTo(RobotState newState);
    bool obstacleAhead(const SensorArray& sensors, float heading) const;

    void updateIdle();
    void updateNavigate(Robot& robot, const SensorArray& sensors, float dt);
    void updateAvoidObstacle(Robot& robot, float dt);
    void updateReplan(Robot& robot, const OccupancyGrid& grid);
    void updateTargetReached();

    bool m_justEnteredAvoid = false;
    int m_collisionCount = 0;
};