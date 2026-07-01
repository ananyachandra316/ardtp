#include "core/DynamicObstacle.h"
#include <cmath>
#include <iostream>

DynamicObstacle::DynamicObstacle(float x, float y, float vx, float vy, float cellSize)
    : m_position(x, y)
    , m_velocity(vx, vy)
    , m_cellSize(cellSize)
{
    m_shape.setSize(sf::Vector2f(cellSize - 2.f, cellSize - 2.f));
    m_shape.setOrigin(sf::Vector2f((cellSize - 2.f) / 2.f, (cellSize - 2.f) / 2.f));
    m_shape.setFillColor(sf::Color(255, 140, 0));  // orange
}

void DynamicObstacle::update(float dt, const OccupancyGrid& grid)
{
    
    m_position.x += m_velocity.x * dt;
    m_position.y += m_velocity.y * dt;

    // Bounce off grid boundaries
    float minX = m_cellSize;
    float maxX = grid.getCols() * m_cellSize - m_cellSize;
    float minY = m_cellSize;
    float maxY = grid.getRows() * m_cellSize - m_cellSize;

    if (m_position.x < minX) { m_position.x = minX; m_velocity.x *= -1.f; }
    if (m_position.x > maxX) { m_position.x = maxX; m_velocity.x *= -1.f; }
    if (m_position.y < minY) { m_position.y = minY; m_velocity.y *= -1.f; }
    if (m_position.y > maxY) { m_position.y = maxY; m_velocity.y *= -1.f; }
}

void DynamicObstacle::addToGrid(OccupancyGrid& grid)
{
    auto cell = grid.pixelToCell(m_position.x, m_position.y);
    m_previousCell = cell;
    grid.setCell(cell.x, cell.y, OccupancyGrid::Cell::Occupied);
}

void DynamicObstacle::removeFromGrid(OccupancyGrid& grid) const
{
    // Only clear our previous cell if it's not a static wall
    // We can't know this without a separate static grid
    grid.setCell(m_previousCell.x, m_previousCell.y, OccupancyGrid::Cell::Free);
}
void DynamicObstacle::draw(sf::RenderWindow& window) const
{
    sf::RectangleShape shape = m_shape;
    shape.setPosition(m_position);
    window.draw(shape);
}