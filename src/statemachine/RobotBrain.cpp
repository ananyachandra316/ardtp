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
    , m_collisionCount(0)
    , m_justEnteredAvoid(false)
    , m_goalPixelX(0.f)
    , m_goalPixelY(0.f)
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

    auto goalPixel   = grid.cellToPixel(goal.col, goal.row);
    m_goalPixelX     = goalPixel.x;
    m_goalPixelY     = goalPixel.y;

    auto robotCell = grid.pixelToCell(robot.getPosition().x, robot.getPosition().y);
    auto path = m_planner.findPath(grid, {robotCell.x, robotCell.y}, m_goal);
    robot.setPath(path, grid.getCellSize());

    transitionTo(RobotState::Navigate);
}

bool RobotBrain::obstacleAhead(const SensorArray& sensors, float heading) const
{
    float halfCone = PI / 4.f;

    for (const auto& reading : sensors.getReadings())
    {
        if (!reading.hitWall) continue;
        if (reading.distance > OBSTACLE_THRESHOLD) continue;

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
    m_justEnteredAvoid = false;

    switch (m_state)
    {
        case RobotState::Idle:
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
            break;
    }
}

void RobotBrain::updateNavigate(Robot& robot, const SensorArray& sensors, float dt)
{
    (void)dt;

    if (robot.hasReachedGoal())
    {
        transitionTo(RobotState::TargetReached);
        return;
    }

    // Disable avoidance when close to goal
    auto pos = robot.getPosition();
    float dgx = pos.x - m_goalPixelX;
    float dgy = pos.y - m_goalPixelY;
    float distToGoal = std::sqrt(dgx * dgx + dgy * dgy);

    if (distToGoal > 40.f && obstacleAhead(sensors, robot.getHeading()))
    {
        m_avoidTimer = 0.f;
        m_collisionCount++;
        transitionTo(RobotState::AvoidObstacle);
    }
}

void RobotBrain::updateAvoidObstacle(Robot& robot, float dt)
{
    m_avoidTimer += dt;

    float newHeading = robot.getHeading() + 0.5f * dt;
    robot.setHeading(newHeading);

    if (m_avoidTimer >= AVOID_DURATION)
        transitionTo(RobotState::Replan);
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
        transitionTo(RobotState::Idle);
    }
}