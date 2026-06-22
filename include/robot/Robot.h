#pragma once

#include <SFML/Graphics.hpp>
#include <SFML/System/Vector2.hpp>
#include "planning/Waypoint.h"
#include "control/PIDController.h"
#include <vector>

class Robot
{
public:
    Robot(float startX, float startY, float radius = 10.f);

    void update(float dt);
    void draw(sf::RenderWindow& window) const;

    void setPath(const std::vector<Waypoint>& path, float cellSize);

    bool hasReachedGoal() const { return m_reachedGoal; }

    sf::Vector2f getPosition() const { return m_position; }
    void setPosition(float x, float y);

    float getHeading() const { return m_heading; }
    void setHeading(float heading) { m_heading = heading; }

    float getRadius() const { return m_radius; }

    // PID tuning — call from outside to adjust at runtime
    void setPIDGains(float Kp, float Ki, float Kd);

private:
    sf::Vector2f m_position;
    float        m_heading;
    float        m_radius;
    float        m_speed;

    std::vector<sf::Vector2f> m_waypoints;
    int                       m_currentWaypoint;
    bool                      m_reachedGoal;

    // PID controller for heading
    PIDController m_headingPID;

    sf::CircleShape    m_shape;
    sf::RectangleShape m_directionIndicator;

    void steerToward(sf::Vector2f target, float dt);
};