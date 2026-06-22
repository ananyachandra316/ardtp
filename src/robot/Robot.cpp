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
    , m_headingPID(2.5f, 0.0f, 0.3f)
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
    m_reachedGoal     = false;
    m_currentWaypoint = 0;
    m_headingPID.reset();

    for (const auto& wp : path)
    {
        float px = wp.col * cellSize + cellSize / 2.f;
        float py = wp.row * cellSize + cellSize / 2.f;
        m_waypoints.push_back(sf::Vector2f(px, py));
    }

    // Skip first waypoint — robot is already there
    if (!m_waypoints.empty())
        m_currentWaypoint = 1;
}

void Robot::update(float dt)
{
    // Once goal is reached stop completely
    if (m_reachedGoal) return;
    if (m_waypoints.empty()) return;

    if (m_currentWaypoint >= static_cast<int>(m_waypoints.size()))
    {
        m_reachedGoal = true;
        m_headingPID.reset();
        return;
    }

    sf::Vector2f target = m_waypoints[m_currentWaypoint];
    sf::Vector2f diff   = target - m_position;
    float dist = std::sqrt(diff.x * diff.x + diff.y * diff.y);

    // Tighter threshold — must get close to each waypoint
    if (dist < 14.f)
    {
        m_currentWaypoint++;
        return;
    }

    steerToward(target, dt);
}

void Robot::steerToward(sf::Vector2f target, float dt)
{
    sf::Vector2f diff = target - m_position;
    float targetAngle = std::atan2(diff.y, diff.x);

    float error      = normaliseAngle(targetAngle - m_heading);
    float correction = m_headingPID.update(error, dt);

    // Cap turn rate
    float maxTurn = 3.f * dt;
    if (correction >  maxTurn) correction =  maxTurn;
    if (correction < -maxTurn) correction = -maxTurn;

    m_heading += correction;
    m_heading  = normaliseAngle(m_heading);

    // Slow down when not facing target to prevent wall cutting
    float angleDiff = std::abs(normaliseAngle(targetAngle - m_heading));
    float speedScale = 1.f - (angleDiff / PI);
    if (speedScale < 0.f) speedScale = 0.f;

    m_position.x += std::cos(m_heading) * m_speed * speedScale * dt;
    m_position.y += std::sin(m_heading) * m_speed * speedScale * dt;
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

void Robot::setPIDGains(float Kp, float Ki, float Kd)
{
    m_headingPID.setGains(Kp, Ki, Kd);
}