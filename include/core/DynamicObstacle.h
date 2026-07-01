#pragma once

#include <SFML/Graphics.hpp>
#include "core/OccupancyGrid.h"

class DynamicObstacle
{
public:
    DynamicObstacle(float x, float y, float vx, float vy, float cellSize);

    void update(float dt, const OccupancyGrid& grid);
    void addToGrid(OccupancyGrid& grid);
    void removeFromGrid(OccupancyGrid& grid) const;
    void draw(sf::RenderWindow& window) const;

    sf::Vector2f getPosition() const { return m_position; }

private:
    sf::Vector2f m_position;
    sf::Vector2f m_velocity;
    float        m_cellSize;
    sf::Vector2i m_previousCell; 
    sf::RectangleShape m_shape;
};