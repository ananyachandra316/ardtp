#include "perception/RayCaster.h"
#include <cmath>

SensorReading RayCaster::castRay(
    const OccupancyGrid& grid,
    sf::Vector2f origin,
    float angle,
    float maxRange) const
{
    float stepSize = grid.getCellSize() * 0.5f; // march in half-cell steps
    float dx = std::cos(angle) * stepSize;
    float dy = std::sin(angle) * stepSize;

    float x = origin.x;
    float y = origin.y;
    float distanceTravelled = 0.f;

    while (distanceTravelled < maxRange)
    {
        x += dx;
        y += dy;
        distanceTravelled += stepSize;

        auto cell = grid.pixelToCell(x, y);

        if (!grid.inBounds(cell.x, cell.y))
        {
            // Hit the world boundary
            return {angle, distanceTravelled, distanceTravelled, true};
        }

        if (grid.getCell(cell.x, cell.y) == OccupancyGrid::Cell::Occupied)
        {
            // Hit a wall
            return {angle, distanceTravelled, distanceTravelled, true};
        }
    }

    // No hit within range
    return {angle, maxRange, maxRange, false};
}