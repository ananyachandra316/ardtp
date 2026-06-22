#include "statemachine/RobotBrain.h"
#include <cmath>
#include <iostream>

static const float PI = 3.14159265f;

RobotBrain::RobotBrain()
    : m_state(RobotState::Idle)
    , m_goal{0, 0}
    , m_hasGoal(false)
    , m_avoidTimer(0.f)
    , m_replanTimer(0.f)
{
}

void RobotBrain::transitionTo(RobotState newState)
{
    std::cout << "State: " << stateToString(m_state)
              << " -> " << stateToString(newState) << std::endl;
    m_state = newState;
}

void RobotBrain::setGoal(Waypoint goal, Robot& robot, const OccupancyGrid& grid)
{
    m_goal    = goal;
    m_hasGoal = true;

    auto robotCell = grid.pixelToCell(robot.getPosition().x, robot.getPosition().y);
    auto path = m_planner.findPath(grid, {robotCell.x, robotCell.y}, m_goal);
    robot.setPath(path, grid.getCellSize());

    transitionTo(RobotState::Navigate);
}

bool RobotBrain::obstacleAhead(const SensorArray& sensors, float heading) const
{
    // Check rays within a 60 degree forward cone
    float halfCone = PI / 7.f;

    for (const auto& reading : sensors.getReadings())
    {
        if (!reading.hitWall) continue;
        if (reading.distance > OBSTACLE_THRESHOLD) continue;

        // Angle difference between ray and heading
        float diff = reading.angle - heading;
        while (diff >  PI) diff -= 2.f * PI;
        while (diff < -PI) diff += 2.f * PI;

        if (std::abs(diff) < halfCone)
            return true;
    }
    return false;
}

void RobotBrain::update(
    Robot&               robot,
    const SensorArray&   sensors,
    const OccupancyGrid& grid,
    float                dt)
{
    switch (m_state)
    {
        case RobotState::Idle:
            updateIdle();
            break;
        case RobotState::Navigate:
            updateNavigate(robot, sensors, dt);
            break;
        case RobotState::AvoidObstacle:
            updateAvoidObstacle(robot, dt);
            break;
        case RobotState::Replan:
            updateReplan(robot, grid);
            break;
        case RobotState::TargetReached:
            updateTargetReached();
            break;
    }
}

void RobotBrain::updateIdle()
{
    // Waiting for a goal — nothing to do
}

void RobotBrain::updateNavigate(Robot& robot, const SensorArray& sensors, float dt)
{
    (void)dt;

    // Check if goal reached
    if (robot.hasReachedGoal())
    {
        transitionTo(RobotState::TargetReached);
        return;
    }

    // Check if obstacle ahead
    if (obstacleAhead(sensors, robot.getHeading()))
    {
        m_avoidTimer = 0.f;
        transitionTo(RobotState::AvoidObstacle);
        return;
    }
}

void RobotBrain::updateNavigate(Robot& robot, const SensorArray& sensors, float dt)
{
    (void)dt;
    (void)sensors;

    // Check if goal reached
    if (robot.hasReachedGoal())
    {
        transitionTo(RobotState::TargetReached);
        return;
    }

    // AvoidObstacle disabled until dynamic obstacles are added in Phase 3
    // A* handles all static wall avoidance
}

void RobotBrain::updateReplan(Robot& robot, const OccupancyGrid& grid)
{
    auto robotCell = grid.pixelToCell(robot.getPosition().x, robot.getPosition().y);
    auto path = m_planner.findPath(grid, {robotCell.x, robotCell.y}, m_goal);

    if (!path.empty())
    {
        robot.setPath(path, grid.getCellSize());
        transitionTo(RobotState::Navigate);
    }
    else
    {
        // No path found — go back to idle
        transitionTo(RobotState::Idle);
    }
}

void RobotBrain::updateTargetReached()
{
    // Goal reached — wait for next goal
}