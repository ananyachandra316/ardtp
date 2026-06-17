#include "robot/Robot.h"
#include <cmath>

static const float PI = 3.14159265f;

static float normaliseAngle(float angle)
{
    while (angle >  PI) angle -= 2.f * PI;
    while (angle < -PI) angle += 2.f * PI;
    return angle;
}

Robot::Robot(float startX, float startY, float radius)
    : m_position(startX, startY)
    , m_heading(0.f)
    , m_radius(radius)
    , m_speed(80.f)
    , m_currentWaypoint(0)
    , m_reachedGoal(false)
{
    m_shape.setRadius(m_radius);
    m_shape.setOrigin(sf::Vector2f(m_radius, m_radius));
    m_shape.setFillColor(sf::Color(100, 180, 255));
    m_shape.setOutlineColor(sf::Color(200, 230, 255));
    m_shape.setOutlineThickness(1.5f);

    m_directionIndicator.setSize(sf::Vector2f(m_radius, 2.f));
    m_directionIndicator.setOrigin(sf::Vector2f(0.f, 1.f));
    m_directionIndicator.setFillColor(sf::Color(255, 255, 100));
}

void Robot::setPath(const std::vector<Waypoint>& path, float cellSize)
{
    m_waypoints.clear();
    m_reachedGoal = false;
    m_currentWaypoint = 0;

    for (const auto& wp : path)
    {
        float px = wp.col * cellSize + cellSize / 2.f;
        float py = wp.row * cellSize + cellSize / 2.f;
        m_waypoints.push_back(sf::Vector2f(px, py));
    }

    // Skip the first waypoint — it's the robot's current cell
    if (!m_waypoints.empty())
        m_currentWaypoint = 1;
}

void Robot::update(float dt)
{
    if (m_waypoints.empty()) return;
    if (m_currentWaypoint >= static_cast<int>(m_waypoints.size()))
    {
        m_reachedGoal = true;
        return;
    }

    sf::Vector2f target = m_waypoints[m_currentWaypoint];
    sf::Vector2f diff   = target - m_position;
    float dist = std::sqrt(diff.x * diff.x + diff.y * diff.y);

    // If close enough to waypoint, advance to next
    if (dist < 20.f * 0.6f)
    {
        m_currentWaypoint++;
        return;
    }

    // Angle to target
    float targetAngle = std::atan2(diff.y, diff.x);
    float angleDiff   = normaliseAngle(targetAngle - m_heading);

    // Cap turn rate
    float maxTurn = 4.f * dt;
    if (angleDiff >  maxTurn) angleDiff =  maxTurn;
    if (angleDiff < -maxTurn) angleDiff = -maxTurn;

    m_heading += angleDiff;
    m_heading  = normaliseAngle(m_heading);

    // Only move forward if roughly facing the target
    if (std::abs(angleDiff) < PI / 4.f)
    {
        m_position.x += std::cos(m_heading) * m_speed * dt;
        m_position.y += std::sin(m_heading) * m_speed * dt;
    }
}

void Robot::steerToward(sf::Vector2f target, float dt)
{
    (void)target;
    (void)dt;
}

void Robot::draw(sf::RenderWindow& window) const
{
    sf::CircleShape shape = m_shape;
    shape.setPosition(m_position);
    window.draw(shape);

    sf::RectangleShape indicator = m_directionIndicator;
    indicator.setPosition(m_position);
    indicator.setRotation(sf::degrees(m_heading * 180.f / PI));
    window.draw(indicator);
}

void Robot::setPosition(float x, float y)
{
    m_position = sf::Vector2f(x, y);
}