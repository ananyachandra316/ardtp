#pragma once

#include <SFML/Graphics.hpp>
#include <SFML/System/Vector2.hpp>
#include "planning/Waypoint.h"
#include <vector>

class Robot
{
public:
    Robot(float startX, float startY, float radius = 10.f);

    // Update robot logic every frame
    void update(float dt);

    // Draw the robot to the window
    void draw(sf::RenderWindow& window) const;

    // Give the robot a new path to follow
    void setPath(const std::vector<Waypoint>& path, float cellSize);

    // Returns true if the robot has reached the end of its path
    bool hasReachedGoal() const { return m_reachedGoal; }

    // Position getters/setters
    sf::Vector2f getPosition() const { return m_position; }
    void setPosition(float x, float y);

    // Heading in radians
    float getHeading() const { return m_heading; }
    void setHeading(float heading) { m_heading = heading; }

    float getRadius() const { return m_radius; }

private:
    sf::Vector2f m_position;
    float        m_heading;
    float        m_radius;
    float        m_speed;        // pixels per second

    // Waypoint following
    std::vector<sf::Vector2f> m_waypoints;  // pixel positions
    int                       m_currentWaypoint;
    bool                      m_reachedGoal;

    sf::CircleShape    m_shape;
    sf::RectangleShape m_directionIndicator;

    // Steer toward a target pixel position
    void steerToward(sf::Vector2f target, float dt);
};