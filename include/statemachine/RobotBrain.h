#pragma once

#include "statemachine/StateMachine.h"
#include "planning/AStarPlanner.h"
#include "planning/Waypoint.h"
#include "perception/SensorArray.h"
#include "core/OccupancyGrid.h"
#include "robot/Robot.h"
#include <vector>

class RobotBrain
{
public:
    RobotBrain();

    void update(
        Robot&              robot,
        const SensorArray&  sensors,
        const OccupancyGrid& grid,
        float               dt
    );

    void setGoal(Waypoint goal, Robot& robot, const OccupancyGrid& grid);

    RobotState getState() const { return m_state; }
    bool isGoalReached() const { return m_state == RobotState::TargetReached; }
    bool justEnteredAvoid() const { return m_justEnteredAvoid; }
    int  getCollisionCount() const { return m_collisionCount; }
    void resetCollisionCount() { m_collisionCount = 0; }

private:
    RobotState   m_state;
    Waypoint     m_goal;
    bool         m_hasGoal;
    AStarPlanner m_planner;

    float m_avoidTimer;
    float m_replanTimer;
    int   m_collisionCount;
    bool  m_justEnteredAvoid;
    float m_goalPixelX;
    float m_goalPixelY;

    static constexpr float OBSTACLE_THRESHOLD = 60.f;
    static constexpr float AVOID_DURATION     = 0.4f;

    void transitionTo(RobotState newState);
    bool obstacleAhead(const SensorArray& sensors, float heading) const;
    void updateNavigate(Robot& robot, const SensorArray& sensors, float dt);
    void updateAvoidObstacle(Robot& robot, float dt);
    void updateReplan(Robot& robot, const OccupancyGrid& grid);
};